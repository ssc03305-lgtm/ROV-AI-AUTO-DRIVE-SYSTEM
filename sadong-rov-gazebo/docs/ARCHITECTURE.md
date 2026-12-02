# ROV 시뮬레이션 구조

```text
worlds/v061_current_cXX.sdf
    ├─ 3D 지형(models/sadong_seabed_collision)
    ├─ Gazebo Buoyancy / Hydrodynamics / Thruster
    └─ ROV 상태, Pose, thrust command topics
                    ↑ ↓
      rov_ai_assist_waypoint_v063.py
        ├─ navigation guidance (nav_guidance_v0613.py)
        ├─ PID for attitude + depth
        └─ restricted AI correction (ai_assist_v063.py)
              └─ Ridge weights (ai_shadow_model_v062.json)
```

- `baseline` 모드: AI 추론을 기록하지만 추진력 보정은 0N
- `assist` 모드: AI 1초 Y변위 예측을 제한된 세계좌표 Y 힘 요구량(최대 ±5N)으로 변환해 목표 방향/전진 추력에 반영
- ROV는 전후 및 수직 추진기만 갖고 독립 횡방향 추진기는 없음
- 추력 명령 안전 제한: 추진기별 ±35N, 합산 전진 한도는 컨트롤러 설정으로 제한
- 불확실한 AI 예측, 분포 밖 입력, 온라인 정확도 저하 시 일반 PID-only 복귀

**이 버전은 AI 자율운항의 안정성과 경로 성능이 검증된 최종 완성본이 아님.**
