# Драйвер радаров Nanoradar для ROS 2 Jazzy

[Инструкция по Waveshare USB-CAN-FD, SocketCAN 1/4 Мбит/с и диагностике SR75](scripts/waveshare_fd_rx.md).

Пакет `ament_python` принимает трафик через `python-can` и SocketCAN. Поддерживается профиль **Object Mode / Track Data Information**. Каждое корректное обновление объекта публикуется отдельно. Узел работает от обычного пользователя, открывает CAN для приёма, восстанавливает сокет после повторного появления поднятого интерфейса. Настройка адаптера и выбор профиля радара выполняются отдельно.

## Источники и границы протокола

- [Карточка SR75](https://www.nanoradar.com/Products_Vehicle-Radar-SR75.html) указывает CAN FD и два режима. Для Object Mode указан цикл 50 мс и до 128 объектов, для Point Cloud Mode — 100 мс и до 1500 точек.
- [SR75 User Manual V2.0](https://omo-oss-file110.thefastfile.com/portal-saas/pg2024112518354788132/cms/file/sr75%20user%20manual%20v2.0.pdf) по указанной ссылке вернул HTTP 403. [Технический документ Nanoradar](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2024/11/R164169-SR75-77GHz-Technical-White-Paper.pdf) указывает CAN FD до 5 Мбит/с, но не задаёт надёжно идентифицируемую заводскую пару arbitration/data для конкретного экземпляра. В тракторном проекте приведён пример Classical CAN на 1 Мбит/с. Скорости вашего экземпляра и BRS сверяйте с параметрами поставщика или стенда. Узел скорости не задаёт.
- [ПО производителя](https://www.nanoradar.com/Tool_Download/6.html) имеет отдельные загрузки для Object Mode и Point Cloud Mode. [Референс `radar_interface`](https://github.com/julumaee/autonomous-tractor-safety-system/tree/105ea77de0d6779b90b22ad2764854373743a7f7/src/radar_interface) работает с объектами, что также описано в [работе Университета Оулу, §7.2.2](https://oulurepo.oulu.fi/bitstream/handle/10024/58288/nbnfioulu-202509115806.pdf?sequence=1#page=44). Референс накапливает обе части по ID в произвольном порядке. Здесь принята строгая последовательность 0→1, описанная в работе. Из `radar_interface` под Apache-2.0 адаптировано только извлечение полей, с указанием авторства. Тесты синтетические.
- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan) под Apache-2.0 предоставляет C++ мост и ROS-интерфейсы CAN/CAN FD. Здесь используется прямой приём из Python. [radar_msgs](https://github.com/ros-perception/radar_msgs) под Apache-2.0 используется как зависимость для стандартных сообщений.
- [Другие открытые форматы Nanoradar](https://github.com/danusha2345/nanoradar-protocols) и [драйвер MR76](https://github.com/MoradSayed/MR76_Radar) содержат сведения по другим моделям. Совместимого публичного декодера Point Cloud Mode SR75 или DBC для этого профиля в найденных источниках нет. Форматы других моделей не используются.

Подтверждение битовой разметки опирается на реализацию и испытания референса. В известном профиле стандартный CAN ID `0x701` передаёт две 8-байтные части. Биты 0–6 первого байта — локальный ID, бит 7 — номер части. Индексы в таблице начинаются с нуля, `a` и `b` обозначают части 0 и 1.

| Величина | Код | Преобразование |
| --- | --- | --- |
| X вперёд | `a[1] << 5 \| a[2] >> 3` | `raw × 0.05 − 100` м |
| Y влево | `(a[2] & 7) << 8 \| a[3]` | `50 − raw × 0.05` м |
| Z вверх | `b[1] << 2 \| b[2] >> 6` | `raw × 0.1 − 30` м |
| Продольная относительная скорость | `a[4] << 2 \| a[5] >> 6` | `raw × 0.25 − 128` м/с |

Знак Y соответствует настройке референса. При первом подключении проверьте по отдельной цели прямо, слева, справа и выше центра радара. Не установлены границы цикла, счётчик объектов, признаки пустого цикла, контрольная сумма и идентификатор поколения пары. Контроль порядка, ID и `pair_timeout` отбрасывает выявляемые пропуски. Потеря сразу двух частей либо редкая подмена части от другого обновления с тем же ID внутри окна протоколом не обнаруживается. Полное 4D облако требует спецификации Point Cloud Mode для конкретной прошивки. Неизвестны его CAN ID, длины и форматы пакетов, границы циклов, масштабы полей и команды переключения режима. Для добавления профиля потребуется декодер и сборщик, транспорт уже принимает CAN FD.

## Установка

Из корня рабочей области, где этот каталог лежит в `src`:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-can can-utils ros-jazzy-radar-msgs
rosdep install --from-paths src/nanoradar_driver --ignore-src -r -y
colcon build --base-paths src/nanoradar_driver --packages-select nanoradar_driver
source install/setup.bash
```

Если `radar_msgs` отсутствует в бинарном репозитории, добавьте [ветку ros2](https://github.com/ros-perception/radar_msgs/tree/ros2) в рабочую область и соберите оба пакета через `colcon build --base-paths src/nanoradar_driver src/radar_msgs --packages-up-to nanoradar_driver`. Для zsh используйте `setup.zsh`.

## Первое подключение

1. Подключите радар по схеме производителя, включая питание, CAN_H/CAN_L, общую землю и согласование концов шины. Проверьте поддержку SocketCAN драйвером USB-адаптера.
2. Найдите адаптер и посмотрите его состояние.

   ```bash
   lsusb
   ip -brief link
   ip -details -statistics link show dev can0
   ```

3. Настройте интерфейс. Подставьте проверенные значения в бит/с и выполните одну команду.

   ```bash
   sudo bash src/nanoradar_driver/scripts/setup_can.sh can0 "$ARBITRATION_BITRATE"
   sudo bash src/nanoradar_driver/scripts/setup_can.sh can0 "$ARBITRATION_BITRATE" "$DATA_BITRATE"
   ```

   После переподключения адаптера снова поднимите интерфейс с теми же скоростями или настройте это средствами ОС. Для Classical CAN можно указать `can_fd: false`. При `can_fd: true` сокет принимает оба типа кадров, включая расширенные ID и полезную нагрузку до 64 байт. Декодер известного профиля использует только стандартные восьмибайтные `0x701`.

4. Проверьте трафик с контрольной целью в поле зрения. Проверьте, что нет bus-off и устойчивого роста ошибок.

   ```bash
   candump -x -e can0
   bash src/nanoradar_driver/scripts/capture_can.sh can0 sr75-session.log
   ```

5. Скопируйте `config/sr75.yaml` для настройки интерфейса, режима CAN и фильтров, затем запустите драйвер.

   ```bash
   ros2 launch nanoradar_driver sr75.launch.py params_file:=/path/to/sr75.yaml
   ros2 topic echo /diagnostics
   ros2 topic echo /radar/points --qos-reliability best_effort --once
   ```

   Параметры драйвера читаются при запуске. Для записи из узла задайте `log_raw_can: true` и путь `raw_can_path` с расширением `.log`. Узел дописывает строки в формате candump. Для сообщений декодера установите `debug: true` и уровень логирования `debug` через аргумент ROS.

6. В RViz2 установите Fixed Frame `radar_link`. Добавьте PointCloud2 `/radar/points` и MarkerArray `/radar/markers` с Best Effort. Каждое облако содержит одну точку. Для просмотра нескольких сообщений используйте Decay Time около 0.2 с. Маркеры обновляются по локальному ID и имеют короткое время жизни. Для Fixed Frame робота задайте положение `radar_link` через URDF или внешний статический TF.

## Воспроизведение

Используйте виртуальную шину, чтобы запись не отправлялась в рабочую CAN-сеть.

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set dev vcan0 up
ros2 run nanoradar_driver radar_node --ros-args -p can_interface:=vcan0
# В другом терминале, если интерфейс в логе назывался can0
canplayer -I sr75-session.log vcan0=can0
```

Для синтетической проверки без записи подайте на vcan0 пару с X=10 м, Y=−1.5 м и Z=1.2 м. Запустите подписчика до передачи.

```bash
printf '%s\n' '(0.000000) vcan0 701#0744C4067D800000' \
  '(0.001000) vcan0 701#874E000000000000' > sr75-synthetic.log
canplayer -I sr75-synthetic.log vcan0=vcan0
```

## Выходные данные и диагностика

| Топик | Тип и представление |
| --- | --- |
| `/radar/points` | `sensor_msgs/msg/PointCloud2`, центроид с полями x/y/z и object_id |
| `/radar/tracks` | `radar_msgs/msg/RadarTracks`, положение и продольная относительная скорость. UUID производен от ключа сессии и ID радара, который может переиспользоваться. Отсутствующие вещественные поля обозначены NaN, классификация — NO_CLASSIFICATION |
| `/radar/scan` | `radar_msgs/msg/RadarScan`, опциональное сферическое представление центроида, углы в радианах. По умолчанию выключено. Амплитуда и доплеровская скорость обозначены NaN |
| `/radar/markers` | `visualization_msgs/msg/MarkerArray`, маркеры заданного визуального размера |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`, состояние сокета, давность CAN, частоты CAN и собранных обновлений, счётчики ошибок и потерь |

Продольная скорость отличается от радиальной. Поля radial_velocity, RCS и SNR в PointCloud2 отсутствуют. Строки классификации, оценка ошибок и соответствие ID физическим целям между запусками недоступны. Метки выходных сообщений используют ROS-время обработки, а пары проверяются по временам приёма CAN. Диагностика различает потерю интерфейса, отсутствие CAN и наличие CAN без собранных пар. Частота и число обновлений объектов измеряются по завершённым парам. Число уникальных целей и частота полных циклов из этого профиля неизвестны. В пустой сцене возможен WARN/STALE. При отсутствии пары узел не публикует даже пустое облако, поскольку подтверждённого сообщения о пустом цикле нет.

## Nav2

В существующий Obstacle Layer добавьте источник `radar`, сохранив текущие источники. Пример фрагмента для локальной карты:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        observation_sources: "scan radar"
        radar:
          topic: /radar/points
          data_type: PointCloud2
          marking: true
          clearing: false
          observation_persistence: 0.0
          obstacle_min_range: 0.2
          obstacle_max_range: 15.0
          min_obstacle_height: 0.05
          max_obstacle_height: 2.0
```

`scan` здесь обозначает уже настроенный источник. Сохраните очистку наблюдаемого пространства по MID-360 или другим подходящим данным. `observation_persistence: 0.0` ограничивает буфер последним наблюдением, но сама по себе не удаляет отмеченные ячейки. Движущиеся цели, задержка очистки и переотражения требуют проверки по записям. Высоты задаются с учётом TF и окна препятствий. [Документация Obstacle Layer](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/)

Пример Collision Monitor для изолированной стендовой проверки. Облако из одного центроида подразумевает `min_points: 1`. В реальной конфигурации сохраните источники Livox и D555, настройте зону по габаритам и тормозному пути и проверьте влияние одиночных ложных отражений.

```yaml
collision_monitor:
  ros__parameters:
    base_frame_id: base_link
    odom_frame_id: odom
    cmd_vel_in_topic: cmd_vel_smoothed
    cmd_vel_out_topic: cmd_vel
    observation_sources: [radar]
    polygons: [RadarStop]
    radar:
      type: pointcloud
      topic: /radar/points
      min_height: 0.05
      max_height: 2.0
      source_timeout: 0.5
    RadarStop:
      type: polygon
      points: "[[1.5, 0.5], [1.5, -0.5], [0.0, -0.5], [0.0, 0.5]]"
      action_type: stop
      min_points: 1
```

Положительный `source_timeout` приводит к остановке и при пустой сцене, поскольку объектный профиль может молчать. Collision Monitor обрабатывает последнее полученное облако, поэтому частые обновления разных объектов могут перекрывать друг друга между проверками. При `source_timeout: 0.0` последнее облако может использоваться после исчезновения объекта или датчика. Проверьте это поведение на стенде до подключения к цепочке команд. Разреженные объектные отметки дополняют лидар и камеру. Драйвер и приведённая интеграция не являются сертифицированной системой функциональной безопасности. [Документация Collision Monitor для Jazzy](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)

## Тесты

```bash
colcon test --base-paths src/nanoradar_driver --packages-select nanoradar_driver
colcon test-result --verbose
```
