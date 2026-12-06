# flight_recorder

비행 중 카메라 프레임과 PX4 상태를 Jetson 디스크에 저장합니다(후처리용). 기록은 **명령을 줄 때만** 시작합니다.

```
IMX219 ─► imx219_camera ─► /camera/image_raw ─┐
Pixhawk ─USB─► MicroXRCEAgent ─► /fmu/out/vehicle_odometry, vehicle_status_v1 ─┤
                                                         flight_recorder ─► ~/flight_logs/<세션>/
```

## 실행

```bash
cd ~/Jetson_Mounted/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch flight_recorder flight_record.launch.py          # Agent + 카메라 + 기록 노드 (기록은 대기 상태)

# 다른 터미널
ros2 run flight_recorder recorder_ctl status                 # camera_ok / px4_ok 확인
ros2 run flight_recorder recorder_ctl start --tag indoor_rc  # 기록 시작
ros2 run flight_recorder recorder_ctl stop                   # 기록 종료 (남은 프레임을 다 쓰고 닫음)
```

같은 기능을 서비스로 직접 호출할 수도 있습니다: `ros2 service call /flight_recorder/start std_srvs/srv/Trigger` (`/stop`, `/status`도 같음).
상태는 `/flight_recorder/state`(JSON 문자열, 1 Hz)로도 나옵니다.

| launch 인자 | 기본값 | 설명 |
|---|---|---|
| `output_dir` | `~/flight_logs` | 세션 폴더 위치 |
| `save_fps` | `0` | 0 = 모든 프레임(30 fps). 예: `10` |
| `format` / `jpeg_quality` | `jpg` / `95` | `png`는 무손실이지만 프레임당 약 1.5 MB이고 CPU 부하가 큼 |
| `autostart` | `false` | `true`면 launch 직후 바로 기록 |
| `record_on_arm` | `false` | `true`면 PX4가 시동 걸릴 때(RC 시동 포함) 시작, 시동 끌 때 종료 |
| `min_free_gb` | `2.0` | 남은 공간이 이보다 작으면 시작을 거부하고, 기록 중이면 자동 종료 |
| `agent` / `agent_dev` | `true` / `/dev/pixhawk` | MicroXRCEAgent를 같이 실행. 이미 따로 실행 중이면 `agent:=false` |
| `camera` / `fps` | `true` / `30` | 카메라 노드를 같이 실행 |

SSH로 실행할 때는 `tmux` 안에서 실행하십시오. 그래야 Wi-Fi가 끊겨도 기록이 계속됩니다.

## QGroundControl과 함께 쓰기

QGC는 **지상 노트북에서 텔레메트리 무선(TELEM1, MAVLink)으로** 연결한 채로 이 노드들과 동시에 씁니다.
Pixhawk USB는 Jetson과의 uXRCE-DDS 전용이라 두 링크가 겹치지 않습니다. QGC를 Jetson에서 띄울 필요는 없고, 현재 구성에서는 USB로 QGC를 붙일 수도 없습니다.

## 실내 RC 비행 절차

1. Jetson 부팅 후 `ros2 launch flight_recorder flight_record.launch.py` (SSH라면 `tmux` 안에서)
2. `recorder_ctl status`에서 `camera_ok: true`, `px4_ok: true` 확인
3. `recorder_ctl start --tag indoor_rc` → RC로 이륙·비행·착륙 → `recorder_ctl stop`
   (또는 launch에 `record_on_arm:=true`를 주면 RC 시동/시동 끄기에 맞춰 자동 시작/종료)
4. `meta.json`의 `frames_dropped_queue_full`, `frames_failed`가 0인지 확인

GPS·광류 센서 없이 실내에서 날면 위치는 빈칸(NaN)이고 자세만 유효합니다.

## 저장 형식

```
~/flight_logs/20261206_140309_indoor_rc/
  images/000000.jpg ...    1280×720 프레임
  frames.csv               idx, file, stamp_ns(센서 SOF), recv_ns, 수신 시점의 최신 odometry(위치·자세·속도), arming_state, nav_state
  odometry.csv             /fmu/out/vehicle_odometry 전부(100 Hz): 보간용
  vehicle_status.csv       시작 시점 상태 + arming/nav_state 변화
  camera_info.yaml         내부 파라미터(카메라 노드가 발행한 값)
  meta.json                설정, 시작/종료 시각, 저장/버린/실패 프레임 수, 종료 이유
```

- `stamp_ns`와 `recv_ns`는 모두 Jetson 시스템 시계(ns)입니다. 프레임 시각의 자세가 필요하면 `odometry.csv`의 `recv_ns`로 보간하십시오(PX4→Jetson 편도 약 5 ms).
- 위치와 자세는 PX4 기준 NED/FRD 좌표이고, 쿼터니언 순서는 (w, x, y, z)입니다. 실내에서 GPS·광류 센서 없이 날면 위치는 NaN(빈칸)이고 자세만 유효합니다.
- 더 자세한 비행 데이터는 PX4 SD 카드의 ulog에 있습니다. ulog의 `vehicle_odometry.timestamp`는 `odometry.csv`의 `timestamp_us`와 같은 PX4 시계입니다.

## 실측 (2026-12-06, 벤치)

1280×720 bgr8 30 fps 입력(합성 영상)을 JPEG q95, writer 스레드 2개로 30초 기록한 결과: **954프레임 저장, 손실 0**, 큐 대기 0, CPU 약 40%(6코어 평균, 합성 영상 발행 포함).
합성 영상은 노이즈가 많아 프레임당 약 590 KB였습니다. 실제 영상은 이보다 작습니다. 1 GB는 대략 1분 분량으로 잡으면 됩니다.

## 카메라가 안 잡힐 때

`no frame from camera`가 나오고 `journalctl -u nvargus-daemon`에 `Device 0 (of 1) is in use`가 보이면, 이전 프로세스가 카메라 세션을 놓지 않은 것입니다.

```bash
sudo systemctl restart nvargus-daemon
```

2026-12-06 확인 당시 `nvargus-daemon` 로그에 CSI 패킷 CRC 오류(`PD_CRC_ERR`)가 6시간 동안 806건 있었습니다. 프레임이 끊기면 리본 케이블 체결을 확인하십시오.
