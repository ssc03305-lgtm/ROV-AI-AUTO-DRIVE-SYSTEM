# PATCH_NOTES — v0.6.1.3

- `nav_guidance_v0613.py`: 해류 세기에 따른 counter-current drag feedforward, 지상 속도 기반 보정, 추력 벡터 기반 목표 Yaw.
- `rov_current_waypoint_v0613.py`: 선행 보상 + Yaw 여유 고려한 가변 추력 제한 및 추가 CSV 진단값.
- `03_run_case_waypoints.ps1`: -MaxSurge 48/52/56, -CurrentComp 0/0.5/1, -BoostPerMps 0/8/16.
- 해저지형, 부력/유체저항 SDF, 기존 PID, 모터별 ±35N 상한, WP 5개 **변경 없음**.
- 이전 v0612 Python 제어기와 v0611 기록은 **참조용으로 보존**함. 실행 PS1은 v0613만 호출.
- Windows Gazebo에서 실제 c05 완주는 미검증. 단위 테스트/ZIP/SDF/파이썬 문법 검증 결과를 참고.
