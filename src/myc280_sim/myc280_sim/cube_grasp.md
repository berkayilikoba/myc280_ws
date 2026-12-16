```markdown
# `cube_grasp` (`CubeGraspDescendNode`) Kullanım Kılavuzu

`src/robot_kol/robot_kol/end_to_end.py` içindeki `CubeGraspDescendNode` (`cube_grasp_descend` düğümü), algı topic'lerinden gelen (veya manuel koordinatlarla tanımlanan) nesne konumlarını `base_footprint` çerçevesine dönüştürüp MoveIt servisleriyle (`IK`, `FK`, `CartesianPath`, `PlanningScene`, `StateValidity`) yakalama ve dikey iniş planı üreten, Tkinter arayüzü ve `/joint_states` üzerinden oynatan ve isteğe bağlı olarak SSH üzerinden uzaktaki `MyCobot280` donanımına eklem noktası dizileri gönderen ROS 2 düğümüdür.

## Ön Koşullar

- ROS 2 çalışma alanı (`~/myc280_ws`) ve `robot_kol` paketinin derlenmiş olması
- MoveIt `move_group` / `demo.launch.py` ve TF ağının (`base_footprint`, `joint1`, `joint6_flange`, algı çerçeveleri) aktif olması
- Uzak robot gönderimi yapılacaksa hedef cihazda `ssh` erişimi ve `pymycobot` (`MyCobot280`) kurulumu

Ortam değişkenlerini yükleme:

```bash
cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

```

## Çalıştırma

### MoveIt ve Simülasyon Başlatma

```bash
cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py

```

### Manuel Koordinat ile Örnek Komut

```bash
cd ~/myc280_ws && colcon build --symlink-install && source install/setup.bash
ros2 run robot_kol end_to_end --ros-args \
  -p manual_coords:=true \
  -p cube_x:=0.22 \
  -p cube_y:=0.0 \
  -p cube_z:=0.09 \
  -p gripper_len:=0.095 \
  -p approach_len:=0.02 \
  -p grasp_descend:=0.02 \
  -p strict_vertical:=false \
  -p relax_tilt:=true \
  -p max_tilt_deg:=15.0 \
  -p j2_offset_deg:=10.0 \
  -p j4_offset_deg:=4.0 \
  -p remote_cmd:="python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}"

```

### Çalışma Akışı

1. **Servis ve TF kontrolü:** `/compute_ik`, `/compute_fk`, `/compute_cartesian_path`, `/apply_planning_scene`, `/check_state_validity` servislerinin ve `base_footprint -> plan_frame` dönüşümünün hazır olmasını bekler; sahnedeki eski küpü temizler ve `openGripper()` ile gripper'ı açar.
2. **Hedef koordinat alma:** `manual_coords:=true` ise `cube_x`, `cube_y`, `cube_z` değerlerini kullanır; `false` ise `nesne_algi_topic` (varsayılan `camera_color_optical_frame`) veya `nesne_robotta_topic` (varsayılan `base_footprint`) üzerinden `PointStamped` mesajı bekler.
3. **Planlama sahnesi ve kinematik:** Küpü (`workspace_cube_3cm`, `SolidPrimitive.BOX`) sahneye ekler, hedef üstü ve yaklaşım pozları için IK ve dikey iniş için Kartezyen yol (`computeCartesian`) hesaplar; eklem ofsetlerini (`j2_offset_deg`, `j2_sag_gain`, `j4_offset_deg`; `j6` sabit `-45.0°`) uygulayarak çarpışma ve eklem sınırı kontrolü yapar.
4. **Önizleme, Tkinter UI ve robot gönderimi:** Hareketi `/joint_states` üzerinden oynatır. `use_ui:=true` ise onay penceresini açar:
* **Onayla ve Robota Gönder (`send`):** Nokta dizisini SSH ile uzak cihaza gönderip çalıştırır; `Grasp Planı` sonrası `grasp_close_delay_s` kadar bekleyip gripper'ı kapatır, taşıma planı sonrası ise bekleyip gripper'ı açar.
* **Taşı (`carry`):** Gripper kapalı halde Home'a döner, `joint1` üzerinden `+90°` dönmüş poz için IK çözer ve taşıma yolunu hazırlar/oynatır.
* **RViz'de Tekrar Oynat (`replay`):** Mevcut grasp planını yeniden oynatır.
* **Home'a Dön (Onaylı) (`home`):** Home pozisyonuna döner, gripper'ı açar ve onaylıysa robota gönderir.
* **Gönderme / Atla (`skip`):** Mevcut turu atlar.
* **Manuel donanım kontrolleri:** `J2 Serbest`, `J2 Kilitle`, `J2 Kaydet`, `Gripper Aç`, `Gripper Kapat` butonları ve `Gripper Döndür (J6)` kaydırıcısı sunar.


5. **Temizlik:** Tur sonunda `finally` bloğunda `workspace_cube_3cm` nesnesini sahneden kaldırır ve özet istatistikleri loglar.

## ROS 2 Topic ve Servis Arayüzleri

### Abonelikler ve Yayınlar

| Arayüz | Yön | Tip | Açıklama |
| --- | --- | --- | --- |
| `nesne_algi_topic` (`/kavrama/nesne_algi`) | Subscribe | `geometry_msgs/msg/PointStamped` | Algıdan gelen 3B nesne noktası (`frame_id` boşsa `camera_color_optical_frame` varsayılır). |
| `nesne_robotta_topic` (`/kavrama/nesne_robotta`) | Subscribe | `geometry_msgs/msg/PointStamped` | Taban/robot çerçevesindeki yedek nesne noktası (`frame_id` boşsa `base_footprint` varsayılır). |
| `/joint_states` | Publish / Subscribe | `sensor_msgs/msg/JointState` | `publish_joint_states:=true` iken kol ve tekerlek eklemlerini yayınlar; `false` ise harici `/joint_states` akışını dinler. |

### Kullanılan MoveIt Servisleri

* `/compute_ik` (`moveit_msgs/srv/GetPositionIK`)
* `/compute_fk` (`moveit_msgs/srv/GetPositionFK`)
* `/compute_cartesian_path` (`moveit_msgs/srv/GetCartesianPath`)
* `/apply_planning_scene` (`moveit_msgs/srv/ApplyPlanningScene`)
* `/check_state_validity` (`moveit_msgs/srv/GetStateValidity`)

## Parametreler

### Planlama, Çerçeve ve Algı

| Parametre | Varsayılan | Açıklama |
| --- | --- | --- |
| `group` | `'arm_group'` | MoveIt planlama grubu adı. |
| `ee_link` | `'joint6_flange'` | Uç-işlevci / flanş bağlantı adı. |
| `spawn_frame` | `'base_footprint'` | Küpün sahneye eklendiği çerçeve (`__init__` içinde `base_footprint` olarak sabitlenir). |
| `plan_frame` | `'joint1'` | IK, FK ve Kartezyen planlamanın yapıldığı referans çerçeve. |
| `nesne_algi_topic` | `'/kavrama/nesne_algi'` | Birincil nesne algı topic'i. |
| `nesne_robotta_topic` | `'/kavrama/nesne_robotta'` | İkincil/yedek nesne koordinatı topic'i. |
| `algi_timeout_s` | `15.0` | Algı topic'inden veri bekleme zaman aşımı (saniye, en az `0.5`). |
| `random` | `false` | Rastgele küp koordinatı üretme (`randomSpawnCube()`) parametresi. |
| `cycles` | `0` | Çalıştırılacak maksimum tur sayısı (`0` ise sonsuz). |
| `manual_coords` | `false` | `true` ise topic beklemek yerine `cube_x`, `cube_y`, `cube_z` değerlerini kullanır (`cube_x/y/z` set edilmişse otomatik `true` olabilir). |
| `cube_x`, `cube_y`, `cube_z` | `0.16`, `0.0`, `0.05` | Manuel hedef küp koordinatları (metre). |
| `ground_z_in_base_link` | `0.10` | `base_link` içindeki zemin yüksekliği parametresi. |
| `cube_frame` | `'base_link'` | Küp çerçevesi parametresi. |
| `cube_size` | `0.03` | Küp kenar uzunluğu (metre, en az `0.005`). |

### Kavrama, Yaklaşım ve Dikeylik

| Parametre | Varsayılan | Açıklama |
| --- | --- | --- |
| `gripper_len` | `0.095` | Flanştan gripper ucuna olan uzunluk (metre). |
| `grasp_descend` | `0.02` | Kavrama noktasında küp üstünden aşağı inme payı (`stand_off = max(0.0, gripper_len - grasp_descend)`). |
| `approach_len` | `0.02` | Hazır poz ile kavrama noktası arasındaki yaklaşım mesafesi (metre, en az `0.01`). |
| `tool_axis` | `'+z'` | Takım ekseni (`+x`, `-x`, `+y`, `-y`, `+z`, `-z`). |
| `strict_vertical` | `true` | `true` ise yalnızca dikey yaklaşıma (`tilt_tolerance_deg` içinde) izin verir. |
| `verify_vertical` | `true` | FK üzerinden takım eğim açısını doğrular. |
| `tilt_tolerance_deg` | `5.0` | İzin verilen maksimum eğim toleransı (derece). |
| `relax_tilt` | `false` | `true` ise eğim açısını `tilt_step_deg` adımlarıyla `max_tilt_deg` sınırına kadar esnetir. |
| `max_tilt_deg` | `25.0` | `relax_tilt:=true` iken üst eğim sınırı (derece). |
| `tilt_step_deg` | `5.0` | Eğim tarama adım açısı (derece, en az `2.0`). |
| `ik_timeout` | `0.30` | Tek bir `/compute_ik` çağrısı zaman aşımı (saniye). |
| `spawn_max_attempts` | `40` | Maksimum deneme sayısı parametresi. |
| `check_points` | `0` | Yol çarpışma kontrolünde örneklenecek nokta sayısı (`0` ise yolun tüm noktaları kontrol edilir). |
| `allow_cube_contact_on_grasp` | `true` | Kavrama ve iniş adımlarında küp temasını (`ignore_cube`) tolere eder. |
| `ignore_collision_links` | `['laser_link', 'base_link', 'base_footprint']` | Çarpışma çifti filtrelemesinde yok sayılan linkler. |
| `log_link` | `'laser_link'` | Her turda `spawn_frame` içindeki konumu loglanan link adı. |
| `arm_base_x` | `-0.01` | Kol tabanı `x` ofseti (`randomSpawnCube()` içinde kullanılır). |
| `keepout_center_deg` | `6.0` | Yasaklı azimut açısı merkezi (derece). |
| `keepout_half_deg` | `40.0` | Yasaklı azimut açısı yarı genişliği (derece). |
| `r_min`, `r_max`, `z_min`, `z_max` | `0.10`, `0.20`, `0.0`, `0.25` | Çalışma hacmi yarıçap ve yükseklik sınırları (metre). |

### Oynatma, Arayüz ve Loglama

| Parametre | Varsayılan | Açıklama |
| --- | --- | --- |
| `publish_joint_states` | `true` | `/joint_states` yayınının bu düğüm tarafından yapılıp yapılmayacağı. |
| `hold_time` | `1.5` | Önizleme sırasında kavrama noktasında bekleme süresi (saniye). |
| `pause_time` | `1.5` | Tur sonunda bekleme süresi (saniye). |
| `move_duration` | `5.0` | Temel hareket oynatma süresi (saniye). |
| `diagnose` | `true` | Planlama başarısız olduğunda ilk turda FK/IK ve yarıçap tanı taraması çalıştırır. |
| `log_ik_target` | `true` | İlk IK hedef koordinat ve yönelimini loglar. |
| `debug` | `false` | Debug log çıktısını etkinleştirir. |
| `use_ui` | `true` | Tkinter onay ve kontrol penceresini açar. |

### Eklem Kalibrasyonu, SSH ve Gripper Donanımı

| Parametre | Varsayılan | Açıklama |
| --- | --- | --- |
| `joint_limits_deg` | `[168.0, 135.0, 150.0, 145.0, 165.0, 180.0]` | Her eklem için mutlak açı sınırı (derece). |
| `limit_margin_deg` | `2.0` | Eklem sınırından düşülen güvenlik payı (derece). |
| `j2_offset_deg` | `10.0` | `joint3_to_joint2` eklemine eklenen sabit ofset (derece). |
| `j2_sag_gain` | `0.0` | Negatif J2 açılarında sarkma telafi katsayısı (`[0.0, 0.5]`). |
| `j4_offset_deg` | `3.0` | `joint5_to_joint4` eklemine eklenen sabit ofset (derece). |
| `send_descend_points` | `6` | İniş yolundan robota gönderilecek alt örnek nokta sayısı (en az `2`). |
| `send_return` | `false` | `true` ise gönderilen nokta listesine dönüş ve home noktalarını da ekler. |
| `ssh_host` | `'192.168.0.200'` | Uzak robot bilgisayarının IP/host adresi (boşsa SSH gönderimi yapılmaz). |
| `ssh_user` | `'agilex'` | SSH kullanıcı adı. |
| `ssh_port` | `22` | SSH port numarası. |
| `ssh_key` | `''` | SSH özel anahtar dosya yolu (`-i`). |
| `remote_dir` | `'/tmp'` | Uzak makinede geçici waypoint dosyasının oluşturulacağı dizin. |
| `remote_format` | `'json'` | Uzak dosyaya yazılacak format: `'json'` veya `'py'` (`JOINT_WAYPOINTS`). |
| `remote_cmd` | `'python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}'` | Uzakta çalıştırılacak komut (`{file}` yer tutucusu geçici dosya yolu ile doldurulur). |
| `remote_timeout` | `180.0` | Uzak komut çalıştırma zaman aşımı (saniye). |
| `robot_port` | `'/dev/ttyACM0'` | Uzak makinede `MyCobot280` seri portu. |
| `robot_baud` | `115200` | Seri haberleşme baud hızı. |
| `gripper_close_angle` | `0` | `openGripper()` içinde `set_gripper_value` çağrısına gönderilen açı (`0..100`). |
| `gripper_open_angle` | `100` | `closeGripper()` içinde `set_gripper_value` çağrısına gönderilen açı (`0..100`). |
| `gripper_speed` | `50` | Gripper ve J6 hareket hızı. |
| `grasp_close_delay_s` | `2.0` | Gönderim sonrası gripper tetiklenmeden önce bekleme süresi (saniye). |

```

```