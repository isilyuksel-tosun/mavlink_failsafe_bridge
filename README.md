# MAVLink – ROS 2 Tabanlı Hata Yönetimi (Failsafe) Köprüsü ve Yer Kontrol İstasyonu (`mavlink_failsafe_bridge`)

**Yazar:** Işıl Yüksel Tosun  
**Kurum:** Konya Teknik Üniversitesi, Yazılım Mühendisliği Bölümü  
**Ortam:** Ubuntu 22.04 LTS · ROS 2 Humble · ArduPilot SITL · PyQt5  

---
<img width="748" height="477" alt="gcs_normal" src="https://github.com/user-attachments/assets/0d9c8aeb-b5e7-4c59-bcee-cdd6d8e74a29" />
*Şekil 1. Normal uçuş (`GUIDED`) sırasında canlı telemetri verileri (7.0 m bağıl irtifa, %88 batarya) ve sağlıklı bağlantı (`BAĞLI (CONNECTED)`) durumu.*
<img width="748" height="477" alt="gcs_failsafe" src="https://github.com/user-attachments/assets/787848ea-1f34-4d4b-af28-72401aca6834" />
*Şekil 2. Yapay bağlantı kesintisi simülasyonu sonrası `LINK_LOST` tespiti, %100 paket kaybı ve otomatik `RTL` (eve dönüş) failsafe geçişi.*
<img width="931" height="502" alt="rqt_graph" src="https://github.com/user-attachments/assets/61e5e91b-2806-4bd4-b76a-1bed0415603d" />
*Şekil 3. `/mavlink_failsafe_bridge` ve `/mavlink_gcs_ui` düğümleri arasındaki `/telemetry/*` ve `/command/*` ROS 2 haberleşme topolojisi (`rqt_graph`).*






## Özet (Abstract)

Bu çalışmada, insansız hava araçlarında (İHA) uçuş kontrolcüsü ile yer kontrol istasyonu (GCS) arasındaki haberleşme sürekliliğini izleyen ve bağlantı kesintisi durumunda otonom koruma mekanizmasını devreye alan **ROS 2 Humble** tabanlı bir ara katman yazılımı (`mavlink_failsafe_bridge`) geliştirilmiştir. Sistem, **ArduPilot SITL** üzerinden UDP soketi aracılığıyla aktarılan standart **MAVLink** telemetri paketlerini ayrıştırarak ROS 2 konu (topic) yapısına dönüştürmekte; paket gecikmesi, paket kaybı oranı ve `HEARTBEAT` zaman aşımını ($20\text{ Hz}$ örnekleme frekansıyla) gerçek zamanlı denetlemektedir. Yapılandırılabilir eşik süresi ($\Delta t > 1.5\text{ s}$) aşıldığında sistem durumu `LINK_LOST` olarak işaretlenmekte ve araca otomatik olarak eve dönüş (`RTL` — *Return to Launch*) komutu iletilmektedir. Geliştirilen mimari, hata enjeksiyonu (*fault injection*) yeteneğine sahip açık temalı bir **PyQt5** yer kontrol arayüzü ile doğrulanmıştır.

**Anahtar Kelimeler:** *MAVLink, ROS 2 Humble, Failsafe, Watchdog, ArduPilot SITL, Telemetri, Yer Kontrol İstasyonu (GCS), PyQt5.*

---

## I. Giriş (Introduction)

İnsansız sistemlerde komuta-kontrol (C2) ve telemetri bağlantısının güvenilirliği, görev kritik operasyonların emniyeti açısından belirleyicidir. Telsiz veya ağ tabanlı haberleşme kanallarında meydana gelen sinyal kayıpları ve yüksek paket gecikmeleri, aracın kontrolsüz kalmasına yol açabilmektedir. Bu projede, gömülü uçuş kontrol yazılımı ile operatör arayüzü arasında donanımdan soyutlanmış, modüler bir yazılım güvenlik katmanı oluşturulması hedeflenmiştir.

---

## II. Sistem Mimarisi ve Yöntem (System Architecture & Methodology)

Sistem üç ana katmandan oluşmaktadır:

1. **Sanal Uçuş Kontrol Katmanı (ArduPilot SITL):** Fiziksel donanıma ihtiyaç duymadan uçuş dinamiğini simüle eder ve `udpin:127.0.0.1:14550` portu üzerinden gerçek zamanlı MAVLink v1/v2 paketleri (`HEARTBEAT`, `GLOBAL_POSITION_INT`, `SYS_STATUS`) üretir.
2. **ROS 2 Haberleşme ve Watchdog Düğümü (`bridge_node`):** `pymavlink` kütüphanesi ile gelen paketleri yakalar, göreli irtifayı milimetreden metreye ($\text{m}$) ölçekler ve sistem sağlığı metriklerini ROS 2 ağına yayınlar.
3. **PyQt5 Yer Kontrol İstasyonu (`gcs_node`):** ROS 2 yayıncılarından aldığı telemetri verilerini $10\text{ Hz}$ arayüz yenileme hızıyla görselleştirir ve test senaryoları için hata enjeksiyonu komutları gönderir.

### A. Watchdog Zaman Aşımı ve Paket Kaybı Modeli

Köprü düğümü, son alınan geçerli `HEARTBEAT` paketinin zaman damgasını ($t_{\text{last}}$) mevcut sistem saati ($t_{\text{now}}$) ile karşılaştırarak geçen süreyi ($\Delta t$) hesaplar:

$$\Delta t = t_{\text{now}} - t_{\text{last}}$$

Bağlantı durumu ve tahmini paket kaybı oranı ($L_{\text{loss}}$) aşağıdaki karar kuralına göre belirlenir:

$$\text{Durum} = \begin{cases} \text{CONNECTED}, & \Delta t \le \tau_{\text{timeout}} \\ \text{LINK-LOST}, & \Delta t > \tau_{\text{timeout}} \end{cases}$$

Burada $\tau_{\text{timeout}} = 1.5\text{ s}$ olarak tanımlanmıştır. Bağlantı `LINK_LOST` durumuna geçtiği anda sistem `MAV_CMD_DO_SET_MODE` üzerinden kontrolcüye `RTL` mod geçiş paketini gönderir.

### B. ROS 2 Haberleşme Arayüzleri

| Topic Adı | Mesaj Tipi | Yön | İşlev |
| :--- | :--- | :---: | :--- |
| `/telemetry/link_status` | `std_msgs/String` | Bridge $\rightarrow$ GCS | Bağlantı durumu (`CONNECTED` / `LINK_LOST`) |
| `/telemetry/flight_mode` | `std_msgs/String` | Bridge $\rightarrow$ GCS | Aktif uçuş modu (`STABILIZE`, `GUIDED`, `RTL`) |
| `/telemetry/altitude` | `std_msgs/Float32` | Bridge $\rightarrow$ GCS | Kalkış noktasına göre bağıl irtifa ($\text{m}$) |
| `/telemetry/battery` | `std_msgs/Float32` | Bridge $\rightarrow$ GCS | Kalan batarya yüzdesi ($\%$) |
| `/telemetry/latency_ms` | `std_msgs/Float32` | Bridge $\rightarrow$ GCS | Ardışık paketler arası gecikme süresi ($\text{ms}$) |
| `/telemetry/packet_loss` | `std_msgs/Float32` | Bridge $\rightarrow$ GCS | Anlık paket kaybı oranı ($\%$) |
| `/command/simulate_link_loss` | `std_msgs/Bool` | GCS $\rightarrow$ Bridge | Yapay bağlantı kesintisi (fault injection) tetikleyicisi |
| `/command/vehicle_action` | `std_msgs/String` | GCS $\rightarrow$ Bridge | Uçuş komutları (`ARM_TAKEOFF`, `RTL`, `GUIDED`) |

---

## III. Kurulum ve Çalıştırma (Installation & Execution)

### 1. Sanal Kontrolcünün Başlatılması
```bash
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter --console --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551
