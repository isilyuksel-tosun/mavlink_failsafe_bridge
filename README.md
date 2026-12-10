# MAVLink – ROS 2 Failsafe Bridge & Ground Control Station (`mavlink_failsafe_bridge`)

**ROS 2 Humble**, **ArduPilot SITL (Software-In-The-Loop)** ve **PyQt5** kullanılarak geliştirilmiş; insansız hava araçlarında MAVLink telemetri akışını, hat gecikmesi/paket kaybı analizini ve bağlantı kopması durumunda otomatik **Failsafe (RTL — Return to Launch)** mekanizmasını yöneten haberleşme ve komuta-kontrol paketidir.

---

## Sistem Mimarisi ve Temel Özellikler

* **MAVLink – ROS 2 Telemetri Köprüsü (`bridge_node`):** ArduPilot SITL üzerinden UDP (`127.0.0.1:14550`) ile gelen `HEARTBEAT`, `GLOBAL_POSITION_INT` ve `SYS_STATUS` paketlerini ayrıştırarak standart ROS 2 topic'lerine (`/telemetry/*`) yayınlar.
* **Watchdog & Otomatik Failsafe Denetimi:** Kontrolcüden gelen `HEARTBEAT` sinyallerini 20 Hz döngüyle izler. Yapılandırılabilir zaman aşımı süresi (`heartbeat_timeout: 1.5s`) aşıldığında bağlantıyı `LINK_LOST` olarak işaretler ve araca otomatik `MAV_CMD_DO_SET_MODE (RTL)` komutu gönderir.
* **Hata Enjeksiyonu (Fault Injection):** Yer Kontrol İstasyonu üzerinden tek tıkla yapay bağlantı kesintisi tetiklenerek failsafe tepki süresi ve aracın eve dönüş davranışı gerçek zamanlı test edilebilir.
* **PyQt5 Yer Kontrol İstasyonu (`gcs_node`):** Uçuş modu, bağıl irtifa, batarya durumu, paket gecikmesi (ms), paket kaybı oranı (%) ve failsafe durumunu anlık görselleştiren hafif komuta-kontrol arayüzü.

---

## ROS 2 Haberleşme Kanalları

| Topic Adı | Mesaj Tipi | Yön | Açıklama |
| :--- | :--- | :---: | :--- |
| `/telemetry/link_status` | `std_msgs/String` | Bridge → GCS | Hat durumu (`CONNECTED` / `LINK_LOST`) |
| `/telemetry/flight_mode` | `std_msgs/String` | Bridge → GCS | Aktif uçuş modu (`STABILIZE`, `GUIDED`, `RTL`) |
| `/telemetry/altitude` | `std_msgs/Float32` | Bridge → GCS | Kalkış noktasına göre bağıl irtifa (m) |
| `/telemetry/battery` | `std_msgs/Float32` | Bridge → GCS | Kalan batarya yüzdesi (%) |
| `/telemetry/latency_ms` | `std_msgs/Float32` | Bridge → GCS | Paketler arası anlık gecikme (ms) |
| `/telemetry/packet_loss` | `std_msgs/Float32` | Bridge → GCS | Hesaplanan paket kaybı oranı (%) |
| `/command/simulate_link_loss` | `std_msgs/Bool` | GCS → Bridge | Yapay bağlantı kopması test anahtarı |
| `/command/vehicle_action` | `std_msgs/String` | GCS → Bridge | Uçuş komutları (`ARM_TAKEOFF`, `RTL`, `GUIDED`) |

---

## Kurulum ve Çalıştırma

### 1. Sanal Uçuş Kontrolcüsünü (ArduPilot SITL) Başlatın
```bash
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter --console --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551
