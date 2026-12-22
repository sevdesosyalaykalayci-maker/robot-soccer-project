# Maç planı (v4): sol defans, sağ defans, saldırgan

## Kim ne yapıyor?
Sol ve sağ, **kendi kalemizden rakip kaleye bakarken** belirlenir.

| Top nerede? | Sol defans | Sağ defans | Saldırgan (Tim, rol Z) |
|---|---|---|---|
| Bizim yarı, solda | Rakibin önünü keser ya da topu saldırgana iter | Kaleyi kapatır | Topun yanında eşlik eder |
| Bizim yarı, sağda | Kaleyi kapatır | Rakibin önünü keser ya da topu saldırgana iter | Topun yanında eşlik eder |
| Rakip yarı | Top soldaysa önde bekler, sağdaysa kaleyi kapatır | Tersi | Topu oynar |

- **Kaleyi kapatmak:** Ceza sahasının 0,4 m önünde, top ile kale arasındaki çizgide durmak. Robot ortayı en fazla 0,4 m geçer. Top kaleye hızlı geliyorsa geleceği noktaya kayar.
- **Orta çizgi:** Top ortadan 0,3 m uzaklaşmadan görev değişmez. Böylece ikisi birden gitmez ya da beklemez.
- **Yardım:** Top o taraftaki defansı geçtiyse ve diğeri hâlâ topun önündeyse, diğeri topu alır.
- **Tek kalınca:** Bir defans cezalıysa ya da görünmüyorsa, öbürü iki tarafı da oynar.
- **Mesaj yok:** Robotlar haberleşmez. Hepsi aynı kamera verisine aynı kuralı uygular.

## Defans rakibi nasıl durduruyor?
1. Top bizim bölgemizdeyse (x < -0,3 m) ve rakip topa 0,5 m'den yakınsa, topun gideceği çizgi tahmin edilir (%25 itme yönü, %75 kale yönü).
2. Bu çizgide toptan 0,4 s önce varılabilen ilk noktaya gidilir.
3. Robot çizgiye **yan** durur. Diferansiyel sürüşlü robot yana kayamaz; yan durunca ileri-geri sürerek topu izler.
4. Top 3 s durursa 2 s oynanır. Amaç kural 7'ye uymak (topu saklamamak).

## Kurallar
- Ceza sahasının derinliği yarıya indi (0,5 m) ve içinde hiçbir robot olamaz. Kod bunu `real_robot.yaml` içindeki `area_depth_scale: 0.5` ve `empty_areas: true` ile uygular.
- `real_field.yaml` içindeki ölçüyü ayrıca küçültme, yoksa alan iki kez yarılanır.
- Ceza sahasında kalan topu hakem çıkarır.

## Simülasyon sonuçları
Topa saldıran rakiplere karşı düzen başına 28 maç, maç başına (5 dk):

| Düzen | Topun ceza sahamıza girişi | Yenen gol |
|---|---|---|
| Kaleci + tek defans (v3) | 3,3 | 0,18 |
| İki defans, taraf paylaşımı yok | 3,4 | 0,25 |
| **Sol + sağ defans (v4)** | **2,1** | **0,14** |

- Yenen gol farkı küçük, şansla da açıklanabilir. Topun ceza sahasına girişindeki azalma daha belirgin.
- İki defansın aynı anda topa gitmesi, sürenin yaklaşık %0,1'i.
- **Bu maçlarda hiç gol atamadık.** Simülatör basit bir 2D simülatör; gerçek robotta deneme yapılmadı.

## Saldırgan için Tim'e öneri
Tim'in Z rolü değişmedi. Ama Z, simülasyonda rakipsiz sahada bile gol atamıyor: şut hızına çıkmıyor ve top ceza sahasının içinde duruyor. Paketteki `Z2` rolü Z ile aynıdır, sadece şutu daha erken ve güçlüdür.

| Rakipsiz saha, 5 dk | Gol |
|---|---|
| Z | 0 |
| Z2 | 10,4 |

Rakip varken Z2 de gol atamadı: robotlar topun iki yanında karşı karşıya kalıp kilitleniyor. Denemek için Tim `role:=Z2` ile başlatır.

## Kurulum (üç robotta da)
Pi'de `~/ros2_ws/src/robocup_team` zaten varsa önce `src` dışına taşı. Depo özel olduğu için Pi'de GitHub girişi yapılmış olmalı.
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```

## Başlatma
Örnek: robot1 saldırgan, robot2 **sol** defans, robot3 **sağ** defans. `defender:=` içinde **önce sol, sonra sağ** yazılır ve üç robotta da sıra aynı olmalıdır. Mavi takımdaysanız `team:=blue` yazın, robot listelerini de ona göre verin.
```bash
# robot1 (saldırgan)
ros2 launch robocup_team real_robot.launch.py robot:=robot1 role:=Z team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2,robot3
# robot2 (sol defans)
ros2 launch robocup_team real_robot.launch.py robot:=robot2 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2,robot3
# robot3 (sağ defans)
ros2 launch robocup_team real_robot.launch.py robot:=robot3 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2,robot3
```

## Sahada deneme sırası
1. Robot sürücüleri **kapalıyken** iki defansı başlat, robotları elle sahaya koy. Topu sola koy: solun logunda `cover` olmamalı, sağda `mode cover` yazmalı. Topu sağa alınca tersi olmalı.
2. Yan duvar kontrolü: robotu yan duvara değdir, logda y yaklaşık +2.33 ya da -2.33 olmalı. Kesik köşede x ve y'nin işaretsiz toplamı yaklaşık 4.58 olmalı. Bu duvar ölçüleri simülasyondan geliyor.
3. `config/real_robot.yaml` içinde `block_speed: 0.3` yap, sürücüleri aç ve topu elle yavaşça kalemize it.
4. Taşma yoksa hızı 0.4, sonra 0.5 yap.
5. En son saldırganı ekle ve üçünü birlikte dene.
