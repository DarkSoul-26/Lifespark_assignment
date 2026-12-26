pub(crate) mod wifi {
    use crate::config::{PASSWORD, SSID};
    use embedded_svc::wifi::{AuthMethod, ClientConfiguration, Configuration};
    use esp_idf_hal::modem::Modem;
    use esp_idf_svc::{
        eventloop::EspSystemEventLoop,
        nvs::EspDefaultNvsPartition,
        wifi::{BlockingWifi, EspWifi},
    };

    pub fn start(modem: Modem) -> anyhow::Result<BlockingWifi<EspWifi<'static>>> {
        let events = EspSystemEventLoop::take()?;
        let nvs = EspDefaultNvsPartition::take()?;
        let mut wifi = BlockingWifi::wrap(EspWifi::new(modem, events.clone(), Some(nvs))?, events)?;
        wifi.set_configuration(&Configuration::Client(ClientConfiguration {
            ssid: SSID
                .trim_end_matches(['\r', '\n'])
                .try_into()
                .expect("SSID too long"),
            password: PASSWORD
                .trim_end_matches(['\r', '\n'])
                .try_into()
                .expect("Password too long"),
            auth_method: AuthMethod::WPA2Personal,
            ..Default::default()
        }))?;
        wifi.start()?;
        loop {
            if wifi.connect().is_ok() && wifi.wait_netif_up().is_ok() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_secs(3));
        }
        println!(
            "Phone: http://{}/",
            wifi.wifi().sta_netif().get_ip_info()?.ip
        );
        Ok(wifi)
    }
}

pub(crate) mod server {
    use crate::{config::V2, imu, shared::led_hz, DROPPED, ONLINE, READ};
    use embedded_svc::{http::Method, io::Write};
    use esp_idf_svc::{http::server::EspHttpServer, sys};
    use std::sync::atomic::Ordering::Relaxed;
    pub fn start() -> anyhow::Result<EspHttpServer<'static>> {
        let mut server = EspHttpServer::new(&Default::default())?;
        let page=br#"<meta name="viewport" content="width=device-width"><title>Motion S3</title>
     <body style="background:#10161c;color:#65e5ba;font:24px system-ui;padding:5%"><h2>Motion S3</h2><pre id="data"></pre>
     <script>async function poll(){try{const r=await fetch('/state',{cache:'no-store',signal:AbortSignal.timeout(1500)});
     document.getElementById('data').textContent=await r.text()}catch{document.getElementById('data').textContent='Offline'}
     setTimeout(poll,40)}poll()</script>"#;
        server.fn_handler::<anyhow::Error, _>("/", Method::Get, move |req| {
            req.into_ok_response()?.write_all(page)?;
            Ok(())
        })?;
        server.fn_handler::<anyhow::Error, _>("/state", Method::Get, |req| {
            let led = if unsafe { sys::gpio_get_level(4) } == 1 {
                "ON"
            } else {
                "OFF"
            };
            let text = format!(
                "LED {led}\n{} Hz / V{}\nSamples {}\nRate {:.2} Hz\nPeak interval error {} us\nEstimated gaps {}\nIMU errors {}\nQueue drops {}\nMQTT drops {}\nMQTT connected {}",
                led_hz(V2),
                if V2 { 2 } else { 1 },
                READ.load(Relaxed),
                imu::RATE_MHZ.load(Relaxed) as f64/1000.0,
                imu::MAX_ERROR.load(Relaxed),
                imu::GAPS.load(Relaxed),
                imu::ERRORS.load(Relaxed),
                DROPPED.load(Relaxed),
                super::mqtt::LOST.load(Relaxed),
                ONLINE.load(Relaxed)
            );
            req.into_ok_response()?.write_all(text.as_bytes())?;
            Ok(())
        })?;
        Ok(server)
    }
}

pub(crate) mod ota {
    use crate::config::PREFIX;
    use embedded_svc::http::Method;
    use esp_idf_svc::{
        http::client::{Configuration, EspHttpConnection, FollowRedirectsPolicy},
        ota::{EspOta, SlotState},
        sys,
    };
    pub fn confirm(read: u32) -> anyhow::Result<()> {
        let mut ota = EspOta::new()?;
        if ota.get_running_slot()?.state == SlotState::Unverified {
            if read < 800 {
                return Err(ota.mark_running_slot_invalid_and_reboot().into());
            }
            ota.mark_running_slot_valid()?;
        }
        Ok(())
    }

    pub fn install(url: &str) -> anyhow::Result<()> {
        let prefix = PREFIX.trim();
        anyhow::ensure!(
            prefix.starts_with("https://")
                && prefix.ends_with("/releases/motion-v2.bin?")
                && url.starts_with(prefix)
                && !url.contains(char::is_whitespace)
                && !url.contains('\0'),
            "Unexpected release URL"
        );
        let mut http = EspHttpConnection::new(&Configuration {
            crt_bundle_attach: Some(sys::esp_crt_bundle_attach),
            buffer_size_tx: Some(3072),
            follow_redirects_policy: FollowRedirectsPolicy::FollowNone,
            timeout: Some(std::time::Duration::from_secs(15)),
            ..Default::default()
        })?;
        http.initiate_request(Method::Get, url, &[])?;
        http.initiate_response()?;
        anyhow::ensure!(http.status() == 200, "S3 HTTP {}", http.status());
        let size: usize = http
            .header("Content-Length")
            .ok_or_else(|| anyhow::anyhow!("Missing size"))?
            .parse()?;
        anyhow::ensure!((1..=0x1f0000).contains(&size), "Image size");
        let mut ota = EspOta::new()?;
        let mut update = ota.initiate_update()?;
        let mut buffer = [0; 2048];
        let mut written = 0;
        while written < size {
            let n = http.read(&mut buffer)?;
            anyhow::ensure!(n > 0 && written + n <= size, "Incomplete image");
            update.write(&buffer[..n])?;
            written += n;
        }
        update.complete()?;
        unsafe { sys::esp_restart() }
    }
}

pub(crate) mod mqtt {
    use crate::{
        config::*,
        network::ota,
        shared::{csv, Sample, BATCH},
        ONLINE,
    };
    use esp_idf_svc::{
        mqtt::client::{Details, EspMqttClient, EventPayload, MqttClientConfiguration, QoS},
        sys,
        tls::X509,
    };
    use std::{
        sync::{
            atomic::{AtomicBool, Ordering::Relaxed},
            mpsc::{sync_channel, Receiver},
        },
        thread,
        time::{Duration, SystemTime, UNIX_EPOCH},
    };

    pub static LOST: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    static SUBSCRIBE: AtomicBool = AtomicBool::new(false);
    pub fn run(input: Receiver<[Sample; BATCH]>) -> anyhow::Result<()> {
        // Wait for SNTP before TLS certificate validation.
        while SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs()
            < 1_735_689_600
        {
            if input.recv_timeout(Duration::from_secs(1)).is_ok() {
                LOST.fetch_add(1, Relaxed);
            }
        }
        let (command, updates) = sync_channel::<String>(1);
        let settings = MqttClientConfiguration {
            client_id: Some(CLIENT),
            client_certificate: Some(X509::pem_until_nul(CERT)),
            private_key: Some(X509::pem_until_nul(KEY)),
            crt_bundle_attach: Some(sys::esp_crt_bundle_attach),
            buffer_size: 3072,
            task_stack: 8192,
            ..Default::default()
        };
        let mut client = loop {
            let command = command.clone();
            match EspMqttClient::new_cb(
                &format!("mqtts://{}:8883", HOST.trim()),
                &settings,
                move |event| match event.payload() {
                    EventPayload::Connected(_) => {
                        SUBSCRIBE.store(!V2, Relaxed);
                        ONLINE.store(true, Relaxed);
                    }
                    EventPayload::Disconnected => ONLINE.store(false, Relaxed),
                    EventPayload::Received {
                        topic: Some(UPDATE),
                        data,
                        details: Details::Complete,
                        ..
                    } if !V2 && data.len() < 2048 => {
                        if let Ok(url) = std::str::from_utf8(data) {
                            let _ = command.try_send(url.to_owned());
                        }
                    }
                    _ => {}
                },
            ) {
                Ok(client) => break client,
                Err(err) => {
                    println!("MQTT start failed: {err}");
                    thread::sleep(Duration::from_secs(3));
                }
            }
        };
        loop {
            if ONLINE.load(Relaxed)
                && SUBSCRIBE.swap(false, Relaxed)
                && client.subscribe(UPDATE, QoS::AtLeastOnce).is_err()
            {
                SUBSCRIBE.store(true, Relaxed);
                thread::sleep(Duration::from_secs(1));
            }
            if let Ok(url) = updates.try_recv() {
                // Treat firmware installation as maintenance. The queue can fill.
                if let Err(e) = ota::install(&url) {
                    println!("OTA failed: {e}");
                }
            }
            if let Ok(batch) = input.recv_timeout(Duration::from_millis(100)) {
                if !ONLINE.load(Relaxed)
                    || client
                        .publish(DATA, QoS::AtMostOnce, false, csv(&batch).as_bytes())
                        .is_err()
                {
                    LOST.fetch_add(1, Relaxed);
                }
            }
        }
    }
}
