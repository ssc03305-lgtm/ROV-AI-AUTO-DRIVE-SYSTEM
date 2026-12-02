# 사동항 ROV v0.6.2 AI 연동 1단계 — SHADOW MODE

## 무엇이 AI인가?
- 기존 c02·c05 **실제 Gazebo 운항 로그**를 이용한 지도학습 기반 선형 Ridge 회귀 모델.
- 입력: Y 속도, 해류 속도, yaw 각, 전진 추력의 Y방향 성분, Yaw 토크, 목표점 Y오차 등.
- 출력: 현재 상태에서 **1초 뒤 예상 Y 이동량(m)**.
- 학습 결과 `ai_shadow_model_v062.json`과 학습 보고서 JSON 포함. scikit-learn/PyTorch 불필요. AI 훈련 스크립트는 순수 Python.
- **AI는 모터에 명령하지 않음**: 모터와 PID는 성공적으로 동작하던 v0.6.1.3 그대로. 미래 위치 예측을 로그에만 기록하는 SHADOW MODE.
- `set_pose` 순간이동 사용하지 않음.

## 중요 연구 제한
- AI 학습 데이터는 `c02`, `c05` 각각 단 한 번 실행된 원시 로그. `c05`는 실패 궤적.
- 학습/테스트는 같은 주행을 시간순 70%/30%로 나눠 평가하였으며, 측정 샘플 간 시간 상관관계가 큼. 독립 시뮬레이션 검증이 아님.
- **v0.6.1.3 실제 운항 데이터가 아직 없으므로**, 모델 일반화, 성능 개선, 안전성은 보장 불가.
- 본 시험은 실제 사동항 유속 관측자료 및 실제 ROV 모델이 아니라 가정 유속과 시험용 ROV를 사용함.
- AI 평가에서 단순한 `현재 Y속도 × 1초` 예측보다 **지속적으로** 좋은지 확인해야 함.

## 실행
1. 기존 Gazebo 서버/GUI/모터 제어기 전부 종료.
2. v0.6.2 ZIP을 Downloads로 압축 해제. 폴더명: `ulleung_gazebo_v062_ai_shadow`.
3. PowerShell A에서:
   `powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v062_ai_shadow\01_run_case_server.ps1" -Case c05`
4. PowerShell B에서:
   `powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v062_ai_shadow\02_run_gui.ps1"`
5. Gazebo ▶ Play.
6. PowerShell C에서 **다른 제어기와 동시에 실행 금지**:
   `powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v062_ai_shadow\10_run_ai_shadow_waypoints.ps1" -Case c05`
7. 결과 로그: `logs\v062_c05_ai_shadow_v062_*.csv`에 `ai_predicted_dy_1s_m`, `ai_predicted_y_1s_m` 컬럼 추가.
8. 운항 완료/실패 후 **별도** PowerShell에서:
   `powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\ulleung_gazebo_v062_ai_shadow\11_evaluate_ai_shadow.ps1" -Case c05`
9. 출력: `reports\v062_ai_shadow_evaluation_c05.json` — AI와 단순 속도예측의 RMSE 비교.

## 다음 단계: 선택적 AI Assist
- 다른 초기 위치·c00/c02/c05 반복시험으로 학습 데이터를 확보한 뒤, 독립 실행에서 RMSE가 기준보다 낮으면 **Yaw 명령에 최대 ±5~10° 정도의 제한된 보정만** 허용하는 AI Assist를 별도 시험할 수 있음.
- 일단은 **c05 성공 여부와 AI 예측 정확도는 서로 다른 시험 결과**임. AI 예측이 좋아도 경유점 도달을 보장하지 않음.
- 향후 강화학습(PPO)으로 학습 가능하지만 초기에는 Gymnasium 환경·reset·step 동기화·보상함수·수천 회의 시뮬레이션이 필요함.
