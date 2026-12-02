# CHANGELOG

## v0.6.3 (2026-12-02)

- 실험용 AI bounded assist 구현; AI on/off 동일 운항 조건 비교
- 기존 v0.6.1.3 물리·PID 유지
- 독립적인 모델 입력 범위·온라인 예측 품질 차단, 기존 안전 추력 한계 유지
- 로그 및 비교보고서 CSV/JSON/MD/SVG 생성기

# CHANGELOG

## v0.6.1.3
- Known test-current feedforward added against uniform +Y cross-current.
- Modest current-proportional motor thrust headroom (48–56 N sum), with yaw torque reserve.
- Added CSV instrumentation and selectable feedforward/boost values for A/B testing.
- Retained v0.6.1.2 as reference; physics/world/waypoints unchanged.
