# Limo Robotuna SSH ile Bağlanma — README

ROS 2 Humble · Ortak WiFi ağı · Ubuntu 22.04 istemci

Bu doküman, Limo aracına aynı ağ üzerinden SSH ile bağlanmak ve ROS 2 Humble ortamını eşleştirmek için gereken adımları içerir. Her adımda komut ve kısa açıklama vardır.

---

## 0. Ön koşullar

| Gereksinim | Kontrol komutu |
|---|---|
| PC ve robot aynı alt ağda | `ip -4 addr` |
| PC'de ROS 2 Humble kurulu | `ls /opt/ros/humble/setup.bash` |
| `nmap` (opsiyonel, IP bulmak için) | `which nmap` |
| Robot açık ve ağa bağlı | router DHCP listesi |

PC tarafında Humble yoksa:

```bash
sudo apt install ros-humble-desktop
```

---

## 1. Robotun IP adresini bul

Aynı ağda olduğunuz için en hızlı yol ağda SSH portu aramaktır.

```bash
nmap -p 22 --open 192.168.1.0/24
```

Kendi alt ağınız farklıysa `ip -4 addr` çıktısındaki aralığı kullanın. `22` portu açık olan adres robottur.

`nmap` yoksa alternatifler:

```bash
arp -a | grep -i -E "limo|agilex"
ping -c1 limo.local
ping -c1 agilex.local
```

Router'ın DHCP istemci listesi de en güvenilir kaynaktır.

Bulduğunuz adresi not edin:

```bash
export ROBOT_IP=192.168.1.42   # kendi değerinizle değiştirin
```

---

## 2. SSH ile bağlan

```bash
ssh agilex@$ROBOT_IP
```

Kullanıcı adı Limo imajlarında genelde `agilex` olur. Şifre için kutudan çıkan dokümana bakın. İlk bağlantıda host key sorulur, `yes` yazın.

Bağlantıyı test etmek için tek komut:

```bash
ssh agilex@$ROBOT_IP 'hostname && hostname -I'
```

SSH anahtarıyla şifresiz giriş (opsiyonel):

```bash
ssh-keygen -t ed25519 -C "limo"
ssh-copy-id agilex@$ROBOT_IP
```

---

## 3. Robotun ROS 2 ortam değerlerini kaydet

SSH oturumu içinde şu dört değeri okuyun. PC tarafında birebir aynı olmak zorundadır.

```bash
echo "distro=$ROS_DISTRO domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION localhost_only=$ROS_LOCALHOST_ONLY"
```

Yorumlama:

- `ROS_DOMAIN_ID` boşsa `0` demektir.
- `RMW_IMPLEMENTATION` boşsa varsayılan `rmw_fastrtps_cpp` kullanılıyor demektir.
- `ROS_LOCALHOST_ONLY=1` ise keşif tamamen kapalıdır ve dışarıdan hiçbir topic görünmez. Bu satırı robotun `~/.bashrc` dosyasından kaldırıp oturumu yenilemek gerekir.

Değerleri kalıcı olarak görmek için:

```bash
grep -nE "ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_LOCALHOST_ONLY" ~/.bashrc
```

---

## 4. PC tarafında ortamı eşleştir

Test sırasında elle export edin, `.bashrc` dosyasına yazmayın. Yanlış domain'i kalıcı hale getirmek sonra saatler kaybettirir.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<robottaki değer>
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=<robottaki değer>
```

`RMW_IMPLEMENTATION` robotta boşsa siz de set etmeyin. Robot `rmw_cyclonedds_cpp` kullanıyorsa aynısını set etmelisiniz, aksi halde keşif paketleri uyuşmaz.

---

## 5. Multicast'in ağdan geçtiğini doğrula

Bu adımı atlamayın. Üniversite ve kurumsal WiFi'larda istemci izolasyonu sık açıktır ve belirti "hiçbir şey görünmüyor" olur, hata mesajı bile çıkmaz.

Bir terminalde:

```bash
ros2 multicast receive
```

Diğerinde:

```bash
ros2 multicast send
```

Alıcıda paket görünmüyorsa sorun ROS'ta değil ağdadır. Bu durumda unicast keşfe geçin. CycloneDDS'te ortam değişkeni yeterlidir:

```bash
export ROS_STATIC_PEERS=$ROBOT_IP
```

Fast DDS'te ortam değişkeni yoktur, XML profiliyle `initialPeersList` tanımlamak gerekir.

---

## 6. Keşfi test et

```bash
ros2 daemon stop && ros2 daemon start
ros2 node list
ros2 topic list
ros2 topic echo /odom --once
```

`node list` dolu ve `echo` veri akıtıyorsa bağlantı tamamdır.

Liste boşsa tanı raporu alın:

```bash
ros2 doctor --report
```

Robot tarafında da aynı komutları çalıştırıp iki listeyi karşılaştırın. Robot kendi node'larını görüp siz görmüyorsanız sorun keşifte; robot da görmüyorsa sorun robotun kendi ortamındadır.

---

## 7. Node'u çalıştır

### Robot üzerinde

Workspace'i robotta derlemek gerekir. Jetson ARM olduğu için PC'de derlenmiş binary kopyalanmaz.

```bash
mkdir -p ~/ws/src && cd ~/ws
colcon build --symlink-install
source install/setup.bash
ros2 run <paket> <node>
```

SSH oturumu kapanınca node ölmesin diye `tmux` kullanın:

```bash
tmux new -s ros
# içinde: source /opt/ros/humble/setup.bash && ros2 run <paket> <node>
# Ctrl+B, sonra D ile ayrıl
```

Tek satırda uzaktan komut çalıştırırken ortam yüklenmez, çünkü etkileşimsiz kabuk `.bashrc` dosyasını okumaz:

```bash
ssh agilex@$ROBOT_IP 'source /opt/ros/humble/setup.bash && ros2 topic list'
```

TTY gerektiren interaktif komutlar için `ssh -t` ekleyin.

### PC üzerinde

Derleme PC'de yapılır; tek gereken adım 4'teki üç değişkenin eşleşmesidir.

```bash
colcon build --symlink-install
source install/setup.bash
ros2 run <paket> <node>
```

---

## 8. Sık çıkan hatalar

| Belirti | Olası neden | Çözüm |
|---|---|---|
| `ros2 topic list` boş | `ROS_DOMAIN_ID` farklı | İki tarafta aynı değeri set et |
| `ros2 topic list` boş | `ROS_LOCALHOST_ONLY=1` | `export ROS_LOCALHOST_ONLY=0` |
| `ros2 multicast receive` sessiz | Ağda istemci izolasyonu, VLAN, WiFi multicast engeli | `ROS_STATIC_PEERS` veya Fast DDS XML profili |
| Liste dolu ama `echo` boş | Farklı `RMW_IMPLEMENTATION` | Aynı RMW'yi set et |
| Liste dolu ama `echo` boş | Firewall UDP 7400–7500 aralığını kesiyor | `sudo ufw status` kontrol et |
| SSH çalışıyor, ROS görmüyor | İki taraf farklı alt ağda | Ağ yapılandırmasını düzelt |
| PC'de WiFi + Ethernet birlikte açık | DDS yanlış arayüzü seçiyor | Arayüz kısıtlaması veya statik peer |
| Ara ara kopma | WiFi güç tasarrufu | `sudo iw dev <iface> set power_save off` |
| `Permission denied (publickey)` | Yanlış kullanıcı adı | `agilex`, `ubuntu` veya imaj dokümanındaki kullanıcı |

Firewall kontrolü:

```bash
sudo ufw status
```

Firewall açıksa DDS keşif paketleri sessizce düşer ve hiçbir hata mesajı görünmez.

---

## 9. Hızlı kontrol listesi

```bash
# 1. IP bul
nmap -p 22 --open 192.168.1.0/24

# 2. SSH
ssh agilex@$ROBOT_IP

# 3. Robot değerleri
echo "domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION lo=$ROS_LOCALHOST_ONLY"

# 4. PC eşleştir
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<değer>
export ROS_LOCALHOST_ONLY=0

# 5. Keşif
ros2 daemon stop && ros2 daemon start
ros2 node list && ros2 topic list

# 6. Veri akışı
ros2 topic echo /odom --once
```

Altı adımın hepsi geçtiyse bağlantı tamamdır.
