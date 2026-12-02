# GitHub 업로드 안내 — Windows

## 준비

이 프로젝트 폴더의 이름을 `sadong-rov-gazebo`로 유지하세요. 업로드 전에는 GitHub 저장소를 **Private**으로 만드는 편이 안전합니다. GIS 자료의 재배포 조건은 별도 확인이 필요합니다.

## 방법 A: GitHub Desktop (간단함)

1. https://desktop.github.com/ 에서 GitHub Desktop 설치 및 로그인
2. `File` → `Add Local Repository` → 이 프로젝트 폴더 선택
3. 저장소가 아니라는 메시지가 나오면 `create a repository here` 선택 (기본 브랜치 `main`)
4. 변경사항 목록에서 비밀키·로그·개인 파일이 없는지 확인
5. 커밋 메시지 `Initial commit: Gazebo ROV AI Assist v0.6.3` 입력 후 `Commit to main`
6. `Publish repository` → 이름 `sadong-rov-gazebo` → **Keep this code private** 선택 → `Publish Repository`
7. GitHub 웹페이지에서 `README.md`, `worlds/`, `models/`, `rov_ai_assist_waypoint_v063.py`가 업로드됐는지 확인

## 방법 B: Git 명령어 (PowerShell)

Git이 설치되어 있다면, GitHub에서 **빈 Private 저장소**를 만들고 다음 명령을 실행하세요. (GitHub에서 README/License/.gitignore를 자동 생성하지 않음)

```powershell
cd "$env:USERPROFILE\Downloads\sadong-rov-gazebo"
git init -b main
git add .
git status
git commit -m "Initial commit: Gazebo ROV AI Assist v0.6.3"
git remote add origin https://github.com/YOUR_USERNAME/sadong-rov-gazebo.git
git push -u origin main
```

`YOUR_USERNAME`을 본인 GitHub 사용자명으로 바꾸세요. GitHub 로그인/인증이 필요합니다. 기존 Git 저장소가 있다면 `git init`과 `git remote add origin`을 반복하지 마세요.

### 이후 업데이트

```powershell
git add .
git commit -m "Update ROV controller and tests"
git push
```

## 업로드 전 체크

- API 키 / 토큰 / 암호는 커밋 금지
- 해저지형의 원천 수심 자료 및 지도 텍스처의 재배포 조건 검토
- `logs/`, `reports/`의 신규 실험 결과는 `.gitignore`로 기본 제외
- `reference_logs/`에는 재학습에 필요한 과거 시뮬레이션 로그 2개가 포함됨 — 공개 전 다시 확인
- `LICENSE`는 **선택하지 않았으므로** 무단 공개 재사용 권한이 부여되는 것은 아님
