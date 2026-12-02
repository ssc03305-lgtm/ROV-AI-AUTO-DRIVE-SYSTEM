# 사동항 ROV v0.6.1.3 — 해류에 따른 자동 모터 추력 보상

v0.6.1.2의 c05 실패를 바탕으로, 단순 상한 증가 대신 **유속 기반 선행 보상(feedforward)**과 **Yaw 토크 여유에 따라 가변적인 수평 추력 상한**을 구현함.

## 원리
- 기존: 실제 속도 오차 `60 × (목표 지상 속도 - 실제 지상 속도)`로 추력 요청
- 신규: 위 속도 오차에 **해류를 반대하는 추정 저항력**을 추가하여 목표 방향 및 추력 요청을 함께 계산
- 시험용 SDF 전후방향 감쇠계수 40N/(m/s), 60N/(m/s)². 균일 해류 속도 U에서 `F_ff = scale × (40 U + 60 U²)`.
- c05(0.5m/s) → scale=1일 때 **35 N** 보상 *추정치*, c02(0.2m/s) → **10.4 N**. 이는 실제 추진기 합산 출력에 단순히 항상 더해지는 값이 아니라 방향/속도 피드백과 합쳐져 요구되는 힘 벡터를 결정함.
- 허용 가능한 전진 합산출력 상한: `min(MaxSurge, 48+BoostPerMps × U)`.
  - 기본: c00=48N, c02=51.2N, c05=56N.
  - Yaw 토크를 요구할 때는 개별 모터 35N을 넘지 않게 상한을 자동으로 더 낮춤(모터당 1N 제어 여유).
- 기존 자세/Roll/Pitch/Yaw/Z PID, 해저지형, 부력, 유체저항, 웨이포인트, 최대 추진기 출력 ±35N은 변경하지 않음.
- 균일한 +Y 해류의 **시험용 값을 제어기에 알려주는 방식**. 현장 해류를 실시간 측정하거나 추정하는 센서는 아직 미구현.

## 실행 (Windows PowerShell)
기존 Gazebo **서버/GUI/제어기 모두 종료** 후 ZIP을 `Downloads`에서 압축 해제. `ulleung_gazebo_v0613_adaptive_current_motor` 폴더 생성 확인.

### A: c05 서버
```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v0613_adaptive_current_motor\01_run_case_server.ps1" -Case c05
```
### B: GUI
```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v0613_adaptive_current_motor\02_run_gui.ps1"
```
▶ Play 클릭.

### C: 해류 자동 보상 포함 운항
```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v0613_adaptive_current_motor\03_run_case_waypoints.ps1" -Case c05 -MaxSurge 56 -CurrentComp 1 -BoostPerMps 16
```
성공 시 `WAYPOINT_REACHED WP01...WP05` 뒤 `ROUTE_COMPLETE` 출력. 실패하더라도 로그 보존.

### A/B 비교 (월드 재시작 필수)
- 완충 전: `-MaxSurge 48 -CurrentComp 0 -BoostPerMps 0`
- 완충 후: `-MaxSurge 56 -CurrentComp 1 -BoostPerMps 16`
- 중간 시험: `-MaxSurge 52 -CurrentComp 0.5 -BoostPerMps 8`
  각 경우 **서버와 GUI를 반드시 처음부터 재시작**해 같은 초기조건으로 비교.

## 로그/진단
- `logs\v061_c05_route_v0613_B56_FF1p0_YYYYMMDD_HHMMSS.csv`
- 위치, Yaw, 모터별 N, `current_ff_N`, `raw_surge_N`, `surge_N`, `surge_limit_N`, `surge_at_limit`, `yaw_headroom_limited` 기록.
- 종료 코드 6: 경유점 150초 시간초과. CSV 끝부분과 콘솔의 `WAYPOINT_STALL_DIAG` 보존.
- `06_emergency_stop.ps1`로 추력 0N 명령 전송 가능. **다른 PID 제어기와 동시 실행 금지.**

## 연구적 한계
이 보상법은 선체 방향·해류의 실제 공간변화를 근사한 규칙 기반 제어임. ROV 자세·횡방향 수동 항력은 단순화되며, *실제 현장 성능 보장 아님.* 0.5m/s에서도 반드시 완주한다는 보장은 없음. c05 결과로 튜닝 필요.
