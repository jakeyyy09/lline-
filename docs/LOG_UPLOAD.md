# Run80 주행 로그 업로드 (log80 → 비공개 GitHub Releases)

주행 알고리즘과 무관한 도구. 원본 로그 폴더(`~/tt02_logs/run80_*`)는 어떤 경우에도 삭제·수정하지 않음.

## 구성
| 항목 | 내용 |
|---|---|
| 저장소 | 비공개 로그 전용 저장소 (코드 저장소와 별도). `--setup` 이 비공개 여부를 확인하고 공개 저장소는 거부 |
| 단위 | 로그 폴더 1개 = Release 1개 (태그 = 폴더 이름) |
| 자산 | `<이름>.tar.gz` (폴더 전체 + run_info.txt), `<이름>.sha256`, `<이름>_run_info.txt`. 1.9 GiB 초과 시 `.tar.gz.partNN` 분할 |
| run_info | 주행 날짜(폴더 이름), 압축 시각, Run 버전(VERSION), 설치 MANIFEST, 소스 커밋(~/lline- HEAD)과 설치본 일치 여부, 파일 목록·크기 |
| 무결성 | 업로드 후 자산 크기 확인 + 다시 내려받아 sha256 비교 (`LOG80_VERIFY=digest` 면 GitHub 계산 sha256 비교) |
| 실패 시 | 원본 폴더·압축본 보존, 재시도 명령 출력. 재시도 시 로그 변경이 없으면 같은 압축본 재사용 |
| 기록 중 | recorder 실행 중인 최신 폴더는 압축만 하고 업로드하지 않음 |
| 설정 파일 | `~/.tt02_run80/logrepo.conf` (LOG80_REPO), `~/.tt02_run80/github_token` (권한 600) |

## 최초 설정 (Jetson 1회)
1. GitHub 에서 fine-grained 토큰 생성: Repository access = 로그 저장소만, Permissions → Contents: Read and write
2. `log80 --setup` → 저장소(owner/repo)와 토큰 입력 (토큰은 화면에 표시되지 않음)

## 사용
- `log80` : 최신 로그 압축·업로드·검증, 다운로드 링크 출력
- `log80 run80_YYYYMMDD_HHMMSS` : 지정 로그
- `log80 --local` : 압축만
- 기록: `~/tt02_logs/<이름>.upload.txt` (Release 링크, sha256)

## 분석 PC / Claude 에서 받기
`bash tools/logs/fetch_log80.sh <owner/repo> [latest|<이름>] [저장 폴더]` — gh 로그인 또는 GITHUB_TOKEN, sha256 검증 후 압축 해제.
