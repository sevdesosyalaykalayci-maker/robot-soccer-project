# Defans (rol D): strateji ve kurulum

## Fikir
Eski defans topun arkasına dolaşmaya çalışıyordu. Rakip topu iterken bu dolanma çok uzun sürüyor ve defans geride kalıyordu. Yeni defans topu kovalamıyor, **rakibin önünü kesiyor**.

## Nasıl karar veriyor?
1. **Tehdit var mı?** Top bizim bölgemizde (x < -0,3 m), bir rakip topa 0,5 m'den yakın ve topu kalemizden uzağa itmiyorsa blok başlar.
2. **Top nereye gidecek?** İtilen top, rakibin merkezinden topa giden doğru boyunca yuvarlanır. Rakip kalemize gitmek istediği için bunu top-kale doğrusuyla karıştırıyoruz (%25 itme yönü, %75 kale yönü).
3. **Nerede durmalı?** Bu çizgide 5 cm aralıklarla noktalar denenir. Topun varış süresi ile robotun varış süresi karşılaştırılır ve toptan 0,4 s önce yetişilen ilk nokta seçilir.
4. **Nasıl durmalı?** Çizgiye **yan** durur. Diferansiyel sürüşlü robot yana kayamaz. Topa dönük dursa kenara gitmek için önce 90° dönmesi gerekir. Yan durunca ileri-geri sürerek topu izler, kaleci gibi.
5. **Top durursa?** 3 s boyunca duran topun başında beklemez, 2 s topu oynar. Amaç kural 7'ye uymak (topu başkalarından saklamamak).
6. **Tehdit yoksa** Tim'in bölge paylaşımı aynen çalışır: bizim yarıda topu defans, rakip yarıda saldırgan oynar.

Bloktan oyuna geçiş ani değil, ağırlıkla yumuşak yapılır. Ceza alanı ve çarpışma filtresi her komutu yine denetler.

## Kural değişikliği (22.12.2026)
Ceza sahası yarıya indi ve içinde hiçbir robot olamaz (kaleci dahil diye yorumladık). `config/real_robot.yaml` içinde:

| Yarıya inen | `area_depth_scale` | `area_width_scale` |
|---|---|---|
| Derinlik (paketteki varsayılan) | 0.5 | 1.0 |
| Genişlik | 1.0 | 0.5 |
| İkisi | 0.5 | 0.5 |

- `empty_areas: true` tüm rolleri iki ceza sahasından da uzak tutar. `real_field.yaml` içindeki ölçüyü ayrıca küçültme, yoksa alan iki kez yarılanır.
- Kaleci artık alanın hemen önünde (0,4 m) durur. Defans onunla çakışmamak için 0,9 m önde bekler.
- **Üç robot da bu ayarları kullanmalı.** Eski kaleci paketi ceza sahasının içinde durur, bu artık kural ihlali.

Yeni kuralla, topa saldıran rakibe karşı 16'şar maç, maç başına (eski defans D1 / yeni defans D):

| Yarıya inen | Yenen gol | Topun ceza sahamıza girişi |
|---|---|---|
| Derinlik | 1,00 / 0,25 | 4,1 / 2,9 |
| Genişlik | 0,12 / 0 | 5,3 / 3,6 |
| İkisi | 0,94 / 0,50 | 4,1 / 2,3 |

Bizim defans maç başına yaklaşık 0,1, kaleci 0,1-0,4 kez alana taştı. Yani ihlal azaldı ama sıfır değil.

## Simülasyon sonucu (eski kuralla)
Maç başına (5 dk) topun bizim ceza alanımıza girme sayısı:

| Durum | Maç | Eski (D1) | Yeni (D) |
|---|---|---|---|
| Topa saldıran rakip | 16 | 7,2 | 2,9 |
| Aynısı, gecikme daha fazla (0,15 + 0,15 s) | 12 | 6,5 | 4,0 |
| Aynısı, faz 1 kalecisi B ile | 12 | 6,4 | 5,3 |
| Mesafeli oynayan rakip | 12 | 0,25 | 0 |

Sınırlar:
- Sonuçlar basit 2D simülatörden. Gazebo'da ve gerçek robotta denenmedi.
- Bu maçlarda takımımız gol atmadı. Yeni defans savunmayı iyileştiriyor, hücumu değil.
- Mesafeli rakibe karşı top daha sık takılıyor (maçta 3,2 yerine 5,4). Takılan topu hakem taşır (kural 10).
- Fazla gecikmede defans maç başına 0,5 çarpışma faulü yaptı (eskisi 1,4).

## Robota kurulum
1. Robotun Pi'sinde GitHub girişinin yapılmış olması gerekir (depo özel).
2. Kur (Pi'de `~/ros2_ws/src/robocup_team` zaten varsa önce `src` dışına taşı):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
```
3. Saha dosyası (`robocup_team/config/real_field.yaml`) pakette hazır; Tim'den dosya beklemene gerek yok.
4. Derle:
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```
5. Başlat (sürücü ayrı terminalde açık olsun, robot adlarını o maça göre değiştir):
```bash
ros2 launch robocup_team real_robot.launch.py robot:=robot2 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2
```

## Saha dosyasını kontrol et (duvarlar ölçülmedi)
Kale çizgileri, kale genişliği ve ceza sahası Tim'in notlarındaki ölçümlerden geliyor. **Yan duvarlar ve kesik köşeler simülasyon değeridir.** Kontrol:
1. Robot sürücüsünü **kapalı** tut (robot hareket etmesin), sadece `real_robot.launch.py` dosyasını başlat.
2. Robotu elle yan duvara değdir. Logdaki `me x .. y ..` satırında y yaklaşık +2.33 ya da -2.33 olmalı (2,5 m eksi robot yarıçapı).
3. Robotu kesik köşenin duvarına değdir. x ve y'nin işaretsiz toplamı yaklaşık 4.58 olmalı.
4. Robotu saha ortasına koy: x ve y sıfıra yakın olmalı. Büyük sapma varsa kamera dönüşümü (`frame_origin_x/y`, `frame_rotation`) uymuyordur.
5. Fark 5 cm'den büyükse okuduğun x ve y değerlerini Claude'a yaz, `boundary` satırı düzeltilir.

## Sahada ilk deneme
1. İlk denemede `config/real_robot.yaml` içinde `block_speed: 0.3` yap.
2. Topu elle yavaşça kalemize doğru it, bir takım arkadaşının robotunu da rakip listesine yazıp topun arkasına koy. Logda `mode block` görünmeli ve robot topun önüne geçmeli.
3. Taşma yoksa hızı 0,4 sonra 0,5 yap.
4. Sorun çıkarsa `role:=D1` ile eski defansa dön.
