# v0.6.3 Patch Notes

- `rov_ai_assist_waypoint_v063.py`: 기존 v0.6.2 Shadow 제어기에서 파생; `--mode baseline|assist` 및 AI bounded world-Y force correction 추가
- `ai_assist_v063.py`: 모델 예측 잔차 계산, OOD 검출, 온라인 RMSE 게이트, ±5N 제한
- `10_run_baseline_v063.ps1` / `11_run_ai_assist_v063.ps1`: A/B 구동
- `12_compare_v063.ps1` + `compare_ai_assist_v063.py`: 최종 도달, 선분 거리 RMSE, 깊이 MAE, 모터 사용량, AI 개입 비중 비교
- `00_check_v063.ps1`: 파일/좌표 확인용 드라이런
- 해저지형, Gazebo 월드, 부력, Hydrodynamics, Thruster, 기본 PID 파라미터는 변경 없음
- AI 모델은 v0.6.2에서 만든 학습 모델을 **재학습하지 않고 그대로 사용**해 동일 모델의 통제된 A/B를 수행
- 실측 Gazebo 운항은 아직 검증되지 않음. 외부 데스크톱 Windows 실행 필요
