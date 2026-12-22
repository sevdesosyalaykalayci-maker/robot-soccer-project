# EE 451 robot futbolu

EE 451 dönem projesi (2026), faz 2: üç robotluk futbol takımının ROS 2 Jazzy paketi.

## Klasörler

| Yol | İçerik |
|---|---|
| `robocup_team/` | ROS 2 paketi: roller, hareket, güvenlik filtresi, 2D simülatör |
| `robocup_team/TEAM_NOTES.md` | Gerçek robotta öğrendiklerimiz. **Önce bunu oku.** |
| `robocup_team/config/` | Robot ayarları (`real_robot.yaml`) ve saha ölçüleri (`real_field.yaml`) |
| `docs/DEFANS_STRATEJISI.md` | Defansın stratejisi, kurulum ve sahada ilk deneme |
| `docs/README_DEFENDER.md` | Defans paketinin İngilizce kılavuzu |

## Durum (22.12.2026)

- Kod: v3 sürümü (kaleci, bir defans, saldırgan). v4 (iki defans) bırakıldı.
- v3 ayarı: ceza sahası derinliği yarıda, içine hiçbir robot giremez.
- Görev tanımı yeniden değişti: kaleci var ve kale büyüyor. Kod yeni kale ölçüsünü henüz içermiyor.
- Yeni defans (rol `D`) sadece 2D simülatörde denendi, gerçek robotta henüz denenmedi.
- `real_field.yaml` içindeki yan duvar ve köşe ölçüleri simülasyon değeridir, sahada kontrol edilmeli.
- v3 kalecisi neredeyse hiç hareket etmez ve topu uzaklaştırmaz.

## Kurulum

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```

`src` içinde eski bir `robocup_team` klasörü varsa önce `src` dışına taşı, yoksa colcon aynı paketi iki kez bulur.

## Testler (ROS gerekmez)

```bash
cd ~/ros2_ws/src/robot-soccer-project/robocup_team
python3 -m pytest -q test
```

## Birlikte çalışma

1. Başlamadan önce: `git switch main && git pull`
2. Kendi dalını aç: `git switch -c isim/konu`
3. Kaydet ve gönder: `git add -A && git commit -m "Ne değişti"`, sonra `git push -u origin HEAD`
4. GitHub'da pull request aç, bir takım arkadaşı bakınca `main` ile birleştir.

Üç robot da maçta aynı `main` sürümünü ve aynı `real_robot.yaml` ayarlarını kullanmalı.
