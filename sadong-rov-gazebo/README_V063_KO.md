# 사동항 ROV Gazebo v0.6.3 — 제한된 AI 보조제어 A/B 실험

## 목적

- v0.6.2의 실제 Ridge 회귀 모델(1초 후 **세계좌표 Y방향 이동량** 예측)을 재사용합니다.
- v0.6.1.3의 **6개 물리 추진기, 부력, 유체저항, Roll/Pitch/Yaw/Z PID, 해류별 SDF**는 유지합니다.
- `baseline`: AI 예측만 기록, 모터 영향 **0N**.
- `assist`: AI의 `예측 Y이동량 - 현재 Y속도×1초` 차이를 이용해 세계좌표 Y방향 힘 요구량을 보정합니다. `F_ai_y = clip(-30 × 예측 잔차 [m], ±5N)`이며 경유점 가까이에서는 더 작아집니다.
- 실제 횡방향 추진기는 없습니다. 보정된 세계좌표 힘을 **목표 Yaw와 전진 추력으로 재분해**합니다. 기존 추진기별 ±35N, 합산 ±56N 및 회전 우선 제한을 유지합니다.
- **실제 해류 관측값, 실제 ROV 제원, 해양 시험 인증이 아닙니다.**

## 안전·품질 조건

AI를 요청하더라도 다음 경우는 항상 **기존 PID만 사용**합니다.

- 학습하지 않은 유속(c00 등), 학습 분포 밖의 비정상적인 입력(OOD)
- 방향 회전 중, 목표점 근처, 속도가 지나치게 높음, 예측이 비정상적으로 큼
- 온라인 검증용 약 1초 뒤 실측 비교 데이터가 8개 미만
- 최근 AI 예측 RMSE가 등속도 모델보다 나쁘거나 0.18m 초과
- 위치 통신 누락 시 **6개 추진기 0N 출력** (기존 제어기 동작)

온라인 품질 평가는 임시적인 안전장치로, 독립 해역에서 검증된 AI 신뢰도 보증이 아닙니다. 가령 AI 오차가 적더라도 운항 오차가 감소하지 않을 수 있습니다.

## 실행 (Windows PowerShell / Miniforge gz-env)

**ZIP을 다운로드 폴더에 모두 압축 해제**하세요. 폴더명은 `sadong-rov-gazebo`여야 합니다.

0. 기존 Gazebo·PID·AI Shadow/Assist 제어기 전부 종료.
1. 파일·경로 사전검사:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\00_check_v063.ps1"
```

2. PowerShell A — c05 서버:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\01_run_case_server.ps1" -Case c05
```

3. PowerShell B — GUI:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\02_run_gui.ps1"
```

4. Gazebo ▶ 재생. PowerShell C — **A차: 기준선 실험**:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\10_run_baseline_v063.ps1" -Case c05
```

5. 기준선 실험 완료 또는 실패 후 **Gazebo 서버·GUI를 종료하여 초기 상태 재설정**. A/B를 동시에 실행하지 말 것.
6. 2~3단계로 c05 서버·GUI 재시작, ▶ 재생.
7. PowerShell C — **B차: AI 보조**:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\11_run_ai_assist_v063.ps1" -Case c05
```

8. 두 회차 종료 후:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\Downloads\sadong-rov-gazebo\12_compare_v063.ps1" -Case c05
```

결과는 `reports/v063_compare_c05.csv`, `.md`, `.json`, `reports/v063_xy_trajectories_c05.svg`입니다.

### 로그 해석

- `ai_gate=ACTIVE`: 모터 제어에 제한적 보정 개입.
- `ai_gate=WORSE_THAN_CV` / `POOR_PREDICTION` / `OOD_FEATURES`: 위험하거나 불확실한 예측에 대한 보정 중지.
- `ai_gate=BASELINE_OFF`: 기준선이므로 AI는 계산·기록만 하고 모터 개입 없음.
- `ai_requested_correction_y_N`: AI가 요구한 보정량. `ai_applied_correction_y_N`: 실제 세계좌표 요구력 벡터에 추가한 양. **실제 측정된 추력과는 구분**합니다.
- `ROUTE_COMPLETE` 콘솔 출력이 실제 경로완주 확인에 가장 명확합니다. 분석기는 `FINISH_HOLD`로 WP05 도달을 추정합니다.
- 실패 시 부분 CSV도 반드시 보존합니다. 미완주 운항과 완주 운항의 전체 RMSE를 단순 비교하면 안 됩니다.
- `segment_error_rmse_m`는 **유한 경유점 선분까지의 거리**를 사용해 예전 무한 직선 오차 집계의 왜곡을 줄였습니다.
- 시간이 wall-clock이어서 실제 Gazebo 시뮬레이션 시간과 정확히 같지 않습니다. 동일 월드·출력 조건의 반복이 필요합니다.

### 주의

- 모델은 **v0.6.1.1의 c02/c05 각 한 차례**를 학습했습니다. 미확인 조건에서 잘못된 보정 가능성이 있어 소규모 보정으로 제한했으며 현장 ROV에는 사용하지 마세요.
- 미래의 파랑, 위치별·수심별 해류 변화는 이번 버전에 없습니다.
- PID/AI 제어기를 **동시에 두 개 실행하면 추진기 명령이 충돌**할 수 있습니다.
- 이상 운동 시 PowerShell C `Ctrl+C` → 필요 시 `06_emergency_stop.ps1` → Gazebo 일시정지.
- 실험 데이터로 쓰기 전에 QGIS GeoTIFF와 OBJ의 절대 좌표/수직기준면 검증이 필요합니다.

## 버전

- v0.6.3: Ridge 기반 소규모 보정, 온라인 예측 성능검증, OOD 차단, 기존 PID 백업, A/B 분석 파일 추가.
- 기존 `v062_*`는 참조용으로 유지합니다.
