# 2026 AUTO RACE 🏆 위고로보틱스상 수상 🏆

<img src="docs/assets/readme/autorace-2026-poster.png" width="300" align="right" alt="2026 AUTO RACE poster" />

**2026 AUTO RACE — 스케일카 자율주행 경진대회 (CO-SHOW / COSS 미래자동차)**

- **일정**<br />시험주행: 2026. 11. 18.(수) ~ 11. 19.(목)<br />본선대회: 2026. 11. 19.(목) ~ 11. 20.(금)
- **장소**<br />광주김대중컨벤션센터 (KDJC)
- **참가 대상**<br />미래자동차 컨소시엄 7개 대학(국민대·계명대·대림대·선문대·아주대·인하대·충북대) 및 학부 재학생 (4인 1팀)
- **플랫폼**<br />WeGo LIMO Pro (카메라·라이다 장착, Jetson Orin NX)
- **지원 사항**<br />지정 차량 LIMO Pro 대여, 시뮬레이션 및 자율주행 알고리즘 교육, 대회기간 숙박 지원
- **주최·문의**<br />COSS 미래자동차 / 국민대학교 미래자동차사업단

<br clear="right" />
<br />

<div align="center">
<table>
<tr>
<td align="center" valign="top" width="180">
  <a href="https://github.com/heojy"><img src="https://github.com/heojy.png?size=200" width="110" height="110" alt="허주영" /></a><br />
  <a href="https://github.com/heojy"><b>허주영</b></a><br />
  <sub>System&nbsp;Architecture<br />Static&nbsp;Avoidance<br />Fork&nbsp;Sign<br />Mission&nbsp;&amp;&nbsp;Integration</sub>
</td>
<td align="center" valign="top" width="180">
  <a href="https://github.com/namgyu021210"><img src="https://github.com/namgyu021210.png?size=200" width="110" height="110" alt="이남규" /></a><br />
  <a href="https://github.com/namgyu021210"><b>이남규</b></a><br />
  <sub><ins><b>Team&nbsp;Lead</b></ins><br />Perception&nbsp;&amp;&nbsp;HSV<br />Cone&nbsp;&amp;&nbsp;Parking<br />Bag&nbsp;Viewer</sub>
</td>
<td align="center" valign="top" width="180">
  <a href="https://github.com/esem5377"><img src="https://github.com/esem5377.png?size=200" width="110" height="110" alt="김은수" /></a><br />
  <a href="https://github.com/esem5377"><b>김은수</b></a><br />
  <sub>YOLO&nbsp;&amp;&nbsp;TensorRT<br />Mission&nbsp;Triggers<br />Speed&nbsp;Bump&nbsp;&amp;&nbsp;Web&nbsp;Monitor</sub>
</td>
<td align="center" valign="top" width="180">
  <a href="https://github.com/okiogummy"><img src="https://github.com/okiogummy.png?size=200" width="110" height="110" alt="진채민" /></a><br />
  <a href="https://github.com/okiogummy"><b>진채민</b></a><br />
  <sub>Debug&nbsp;Viewer<br />Branch&nbsp;Testing</sub>
</td>
</tr>
</table>
</div>

<br />

## 프로젝트 개요

- **팀명**: Clothoid-A
- **차량**: WeGo LIMO Pro (Jetson Orin NX)
- **센서**: Orbbec DaBai DC1 카메라, YDLidar Tmini Plus, IMU
- **소프트웨어**: ROS 2 Humble / Ubuntu 22.04, Python / C++

> 2025년 ROS 1 코드는 `ros1-2025` 브랜치에 보관되어 있으며, 회고 문서는 [`docs/2025_retrospective.md`](docs/2025_retrospective.md)에서 확인할 수 있습니다.

## 아키텍처

자율주행 스택은 **미션·기능별 ROS 2 패키지 + `twist_mux` 우선순위 중재** 구조로 구성됩니다.
각 노드는 `/cmd_vel`을 직접 발행하지 않고, 자신에게 할당된 `twist_mux` 입력 토픽으로만 명령을 발행합니다.

```
카메라 ─ clothoid_image_hub / clothoid_lane ── /speed_limit ──┐
  │        (lane_main, speed_zone, stopline)                  ▼
  │            │ /stopline_detected                    lane_main ── cmd_vel_lane ──┐
  ├─ clothoid_yolo ── /detections ─┐                                               │
  │                                ▼                                               ▼
  │                         clothoid_mission ── cmd_vel_state ───────────────► twist_mux ─ /cmd_vel ─ limo_base
  │                          │  │  /direction_flag, /parking_flag, /speed_limit    ▲   ▲
  │                          │  └──────────────► clothoid_parking ── cmd_vel_parking┘   │
라이다 ─ clothoid_lidar ── cmd_vel_cone / cmd_vel_avoid ────────────────────────────────┘
```

- 토픽 및 메시지 정의는 [`docs/INTERFACES.md`](docs/INTERFACES.md)에 정리되어 있습니다.
- 패키지별 상세 설명과 담당은 [`docs/PACKAGES.md`](docs/PACKAGES.md)를 참고하세요.

## 구성

```
ros2_ws/src/
  clothoid_interfaces/   공유 메시지 정의 (Detection, DetectionArray)
  clothoid_common/       공유 유틸리티 (이미지 변환 등)
  clothoid_image_hub/    카메라 30Hz 입력 수신 후 다운스케일/BEV 토픽 발행 (C++)
  clothoid_bringup/      센서·드라이버 launch, topics.yaml, twist_mux.yaml
  limo_base/             수정된 본체 드라이버 (애커만 /odom, 조향 스케일·한계 등)
  clothoid_lane/         차선 추종, 바닥 마크 서행 구간, 정지선 검출 (OpenCV)
  clothoid_yolo/         YOLO/TensorRT 표지판·신호등 추론 -> /detections
  clothoid_lidar/        장애물 추출, 러버콘 코스 주행
  clothoid_parking/      T자 주차
  clothoid_finish/       주차 이후 좌측 노란선 추종 및 종료선 정지
  clothoid_mission/      미션 상태 로직 (정지·서행·방향·주차·방지턱 신호)
  clothoid_debug/        RViz 시각화 (주행 명령 없음)
  clothoid_monitor/      Flask 기반 웹 모니터링 대시보드 (2D LiDAR BEV 등)
docker/                  노트북 개발용 Docker 이미지 (Humble, amd64)
scripts/                 Jetson 환경 설정, 녹화, preflight 등 실행 스크립트
tools/                   뷰어, 리플레이, 캘리브레이션·검증 도구
docs/                    인터페이스, 패키지, 마이그레이션, 필드 테스트 문서
```

## 빌드 및 실행

### 1. 문서 확인
먼저 [`docs/INTERFACES.md`](docs/INTERFACES.md), [`docs/PACKAGES.md`](docs/PACKAGES.md), [`docs/PORTING_GUIDE.md`](docs/PORTING_GUIDE.md)를 확인하세요.

### 2. 노트북 (Docker 개발 환경)
[`docker/README.md`](docker/README.md)에 따라 개발 이미지를 빌드한 뒤 `ros2_ws`에서 빌드합니다.

```bash
cd ros2_ws
colcon build --symlink-install
```

### 3. LIMO (Jetson Orin NX)

```bash
source scripts/env_jetson.sh
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch clothoid_bringup bringup.launch.py
ros2 launch clothoid_lane lane.launch.py
```

전체 마이그레이션 계획 및 진행 현황은 [`docs/MIGRATION_PLAN.md`](docs/MIGRATION_PLAN.md)에서 확인할 수 있습니다.

## 협업 규칙

- 미션당 1개 패키지, 패키지당 1명 담당을 원칙으로 하며 개인 브랜치에서 작업 후 PR로 병합합니다.
- rosbag, 모델 가중치, 데이터셋은 git에 커밋하지 않고(`.gitignore`) 외부 저장소로 공유합니다.
- 파일 줄바꿈은 LF를 사용합니다(`.gitattributes`). Windows 환경에서는 `git config core.autocrlf input`을 설정하세요.
