#!/bin/bash
# Run80 주행 로그 -> 비공개 GitHub 저장소 Releases 업로드 (주행 알고리즘과 무관, log80 명령이 호출)
#   log80                 최신 로그 폴더 압축 + 업로드 + 무결성 확인 + 다운로드 링크 출력
#   log80 <폴더 이름>      지정 로그 (예: log80 run80_20261212_023723)
#   log80 --local         압축만 (업로드 안 함, 이전 log80 동작)
#   log80 --setup         최초 설정: 로그 저장소(owner/repo) + 토큰 등록·검증
# 원칙: 원본 로그 폴더는 어떤 경우에도 삭제·수정하지 않음. 업로드 실패 시 압축 파일도 보존.
# 설정: ~/.tt02_run80/logrepo.conf (LOG80_REPO=owner/repo), 토큰 ~/.tt02_run80/github_token (권한 600)
# 환경 변수: LOG80_VERIFY=download(기본: 업로드본을 다시 내려받아 sha256 비교) | digest(GitHub 계산 sha256 만 비교)
set -u
CFG_DIR="$HOME/.tt02_run80"; CONF="$CFG_DIR/logrepo.conf"; TOKF="$CFG_DIR/github_token"
LOGS="${TT02_LOG_ROOT:-$HOME/tt02_logs}"; WS="${TT02_WS:-$HOME/tt02_run80_ws}"; SRC_ROOT="${RUN80_SRC_ROOT:-$HOME/lline-}"
API="${LOG80_API:-https://api.github.com}"; UPL="${LOG80_UPLOADS:-https://uploads.github.com}"
PART=$(( ${LOG80_PART_MB:-1900} * 1024 * 1024 ))   # Release 자산 1개 한도(2 GiB) 아래로 분할
say() { echo "[log80] $*"; }
die() { echo "[log80] 실패: $*" >&2; exit 1; }
need() { command -v "$1" >/dev/null || die "$1 없음 ($2)"; }
need curl "sudo apt install curl"; need python3 "python3 필요"; need sha256sum "coreutils"; need tar "tar"
jget() { python3 -I -c 'import json,sys
d=json.load(sys.stdin)
for k in sys.argv[1].split("."):
    d = d[int(k)] if isinstance(d, list) else (d.get(k) if isinstance(d, dict) else None)
    if d is None: break
print("" if d is None else d)' "$1"; }

# ---------------------------------------------------------------- 설정
setup() {
  mkdir -p "$CFG_DIR"; chmod 700 "$CFG_DIR"
  local repo tok code body
  read -r -p "로그 저장소 (owner/repo, 비공개): " repo
  [[ "$repo" =~ ^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$ ]] || die "형식 오류: $repo"
  read -r -s -p "GitHub 토큰 (입력 내용은 표시되지 않음): " tok; echo
  [ -n "$tok" ] || die "토큰 없음"
  body=$(mktemp); code=$(curl -sS -o "$body" -w '%{http_code}' -H "Authorization: Bearer $tok" -H "Accept: application/vnd.github+json" "$API/repos/$repo") || { rm -f "$body"; die "GitHub 접속 실패 (네트워크 확인)"; }
  [ "$code" = 200 ] || { rm -f "$body"; die "저장소 확인 실패 HTTP $code (저장소 이름·토큰 권한 확인)"; }
  [ "$(jget private < "$body")" = True ] || { rm -f "$body"; die "저장소가 비공개가 아님: 주행 로그는 비공개 저장소만 허용"; }
  [ "$(jget permissions.push < "$body")" = True ] || say "주의: 토큰에 쓰기 권한이 확인되지 않음 (Contents: Read and write 필요)"
  rm -f "$body"
  umask 077; printf '%s' "$tok" > "$TOKF"; chmod 600 "$TOKF"
  printf 'LOG80_REPO=%s\n' "$repo" > "$CONF"
  say "설정 완료: $repo (토큰 $TOKF, 권한 600)"
}
[ "${1:-}" = --setup ] && { setup; exit $?; }

LOCAL=0; [ "${1:-}" = --local ] && { LOCAL=1; shift; }
# ---------------------------------------------------------------- 대상 로그
if [ -n "${1:-}" ]; then D="$LOGS/${1%/}"; else D=$(ls -1dt "$LOGS"/run80_*/ 2>/dev/null | head -1); D="${D%/}"; fi
[ -n "$D" ] && [ -d "$D" ] || die "로그 폴더 없음 (${1:-$LOGS/run80_*})"
N=$(basename "$D")
REC=0; pgrep -f recorder_node >/dev/null && [ "$D" = "$(ls -1dt "$LOGS"/run80_*/ 2>/dev/null | head -1 | sed 's,/$,,')" ] && REC=1
[ $REC = 1 ] && say "주의: 기록 중인 폴더 (현재까지 내용만 압축, 업로드는 하지 않음 -> run80 종료 후 log80 다시 실행)"

# ---------------------------------------------------------------- 실행 정보 (날짜·Run 버전·커밋)
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
VER=$(cat "$WS/VERSION" 2>/dev/null || echo unknown)
MAN_I=$(sha256sum "$WS/MANIFEST.sha256" 2>/dev/null | cut -c1-12); MAN_I=${MAN_I:-unknown}
COMMIT=unknown; CMATCH=unknown
if git -C "$SRC_ROOT" rev-parse HEAD >/dev/null 2>&1; then
  COMMIT=$(git -C "$SRC_ROOT" rev-parse HEAD)
  MAN_S=$(git -C "$SRC_ROOT" show HEAD:tt02_run80_ws/MANIFEST.sha256 2>/dev/null | sha256sum | cut -c1-12)
  [ "$MAN_S" = "$MAN_I" ] && CMATCH=yes || CMATCH="no (소스 저장소 HEAD 와 설치본 MANIFEST 다름: 설치 후 pull 했거나 다른 버전 설치)"
fi
DRIVE_DATE=$(echo "$N" | sed -n 's/^run80_\([0-9]\{4\}\)\([0-9]\{2\}\)\([0-9]\{2\}\)_\([0-9]\{2\}\)\([0-9]\{2\}\)\([0-9]\{2\}\)$/\1-\2-\3 \4:\5:\6/p')
INFO="$TMP/run_info.txt"
{
  echo "log_name=$N"
  echo "drive_date=${DRIVE_DATE:-unknown} (폴더 이름 기준, Jetson 현지 시각)"
  echo "packed_at=$(date '+%Y-%m-%d %H:%M:%S %z')"
  echo "run_version=$VER"
  echo "install_manifest=$MAN_I"
  echo "source_commit=$COMMIT"
  echo "source_commit_matches_install=$CMATCH"
  echo "host=$(hostname)"
  echo "recording_in_progress=$REC"
  echo "files:"
  ( cd "$D" && find . -type f -printf '%P\t%s\n' | sort )
} > "$INFO"

# ---------------------------------------------------------------- 압축 (원본 폴더는 읽기만)
A="$LOGS/$N.tar.gz"
if [ $REC = 0 ] && [ -f "$A" ] && [ -f "$LOGS/${N}_run_info.txt" ] && tar -tzf "$A" >/dev/null 2>&1 && [ -z "$(find "$D" -newer "$A" -print -quit)" ]; then
  cp "$LOGS/${N}_run_info.txt" "$INFO"; say "기존 압축본 재사용 (로그 변경 없음): $A"   # 재시도·재실행 시 같은 파일 = 같은 sha256
else
tar -czf "$A.tmp" -C "$LOGS" "$N" -C "$TMP" --transform "s,^run_info.txt,$N/run_info.txt," run_info.txt || { rm -f "$A.tmp"; die "압축 실패 (원본 $D 그대로)"; }
mv -f "$A.tmp" "$A"
tar -tzf "$A" >/dev/null || die "압축 파일 검사 실패: $A (원본 $D 그대로)"
cp "$INFO" "$LOGS/${N}_run_info.txt"
fi
SUM=$(sha256sum "$A" | cut -d' ' -f1); SIZE=$(stat -c %s "$A")
say "압축: $A ($(du -h "$A" | cut -f1), sha256 ${SUM:0:16}…) / Run $VER / commit ${COMMIT:0:10}"
[ $LOCAL = 1 ] || [ $REC = 1 ] && exit 0

# ---------------------------------------------------------------- 업로드
[ -f "$CONF" ] && [ -f "$TOKF" ] || { say "업로드 설정 없음 -> 'log80 --setup' 실행 후 'log80 $N' (압축본·원본 보존)"; exit 1; }
# shellcheck disable=SC1090
. "$CONF"; REPO="${LOG80_REPO:-}"; [ -n "$REPO" ] || die "LOG80_REPO 비어 있음 ($CONF)"
TOKEN=$(cat "$TOKF")
fail_keep() { echo "[log80] 업로드 실패: $*" >&2; echo "[log80] 원본 보존: $D" >&2; echo "[log80] 압축본 보존: $A  -> 네트워크 확인 후  log80 $N  로 재시도" >&2; exit 1; }
gh_api() {   # gh_api METHOD URL [curl 옵션...] -> 본문 $TMP/resp, 상태 코드 출력
  local m=$1 u=$2; shift 2
  curl -sS -o "$TMP/resp" -w '%{http_code}' -X "$m" -H "Authorization: Bearer $TOKEN" -H "Accept: application/vnd.github+json" \
       -H "X-GitHub-Api-Version: 2022-11-28" --retry 3 --retry-delay 3 "$@" "$u" || echo 000
}
TAG="$N"
code=$(gh_api GET "$API/repos/$REPO/releases/tags/$TAG")
if [ "$code" = 404 ]; then
  BODY=$(python3 -I -c 'import json,sys; print(json.dumps({"tag_name":sys.argv[1],"name":sys.argv[2],"body":open(sys.argv[3]).read().split("files:")[0]}))' \
         "$TAG" "$N  (Run $VER, ${COMMIT:0:10})" "$INFO")
  code=$(gh_api POST "$API/repos/$REPO/releases" -H "Content-Type: application/json" -d "$BODY")
  [ "$code" = 201 ] || fail_keep "Release 생성 HTTP $code $(jget message < "$TMP/resp" 2>/dev/null)"
elif [ "$code" != 200 ]; then fail_keep "Release 조회 HTTP $code $(jget message < "$TMP/resp" 2>/dev/null) (토큰·저장소 확인: log80 --setup)"; fi
RID=$(jget id < "$TMP/resp"); cp "$TMP/resp" "$TMP/release.json"

# 업로드할 파일: 압축본(2 GiB 초과 시 분할) + sha256 목록 + 실행 정보
UP=()
if [ "$SIZE" -gt "$PART" ]; then
  split -b "$PART" -d -a 2 "$A" "$TMP/$N.tar.gz.part" || fail_keep "분할 실패"
  for p in "$TMP/$N.tar.gz.part"*; do UP+=("$p"); done
  say "크기 $(du -h "$A" | cut -f1) > 1.9 GiB -> ${#UP[@]}개로 분할 업로드"
else UP+=("$A"); fi
( cd "$(dirname "${UP[0]}")" && sha256sum "${UP[@]##*/}" ) > "$TMP/$N.sha256"
[ ${#UP[@]} -gt 1 ] && echo "$SUM  $N.tar.gz" >> "$TMP/$N.sha256"
cp "$INFO" "$TMP/${N}_run_info.txt"
UP+=("$TMP/$N.sha256" "$TMP/${N}_run_info.txt")

asset_id() { python3 -I -c 'import json,sys
for a in json.load(open(sys.argv[1])).get("assets",[]):
    if a["name"]==sys.argv[2]: print(a["id"], a["size"], (a.get("digest") or "")); break' "$TMP/release.json" "$1"; }
# 이번 업로드 목록에 없는 이전 자산(이전 분할 조각 등) 제거 -> Release 에는 현재 압축본만
for nm in $(python3 -I -c 'import json,sys; print(" ".join(a["name"] for a in json.load(open(sys.argv[1])).get("assets",[])))' "$TMP/release.json"); do
  keep=0; for f in "${UP[@]}"; do [ "$(basename "$f")" = "$nm" ] && keep=1; done
  [ $keep = 1 ] && continue
  read -r aid _ <<< "$(asset_id "$nm")"; code=$(gh_api DELETE "$API/repos/$REPO/releases/assets/$aid")
  [ "$code" = 204 ] && say "이전 자산 제거: $nm" || fail_keep "이전 자산 제거 실패 $nm HTTP $code"
done
for f in "${UP[@]}"; do
  nm=$(basename "$f"); sz=$(stat -c %s "$f"); sh=$(sha256sum "$f" | cut -d' ' -f1)
  read -r aid asz adg <<< "$(asset_id "$nm")"
  if [ -n "${aid:-}" ]; then
    if [ "$asz" = "$sz" ] && [ "${adg:-}" = "sha256:$sh" ]; then say "이미 업로드됨(같은 sha256): $nm"; continue; fi
    code=$(gh_api DELETE "$API/repos/$REPO/releases/assets/$aid"); [ "$code" = 204 ] || fail_keep "기존 자산 교체 실패 $nm HTTP $code"
  fi
  say "업로드: $nm ($(du -h "$f" | cut -f1))"
  code=$(gh_api POST "$UPL/repos/$REPO/releases/$RID/assets?name=$nm" -H "Content-Type: application/octet-stream" --data-binary "@$f")
  [ "$code" = 201 ] || fail_keep "$nm 업로드 HTTP $code $(jget message < "$TMP/resp" 2>/dev/null)"
done

# ---------------------------------------------------------------- 무결성 확인
code=$(gh_api GET "$API/repos/$REPO/releases/$RID"); [ "$code" = 200 ] || fail_keep "업로드 확인 조회 HTTP $code"
cp "$TMP/resp" "$TMP/release.json"
for f in "${UP[@]}"; do
  nm=$(basename "$f"); sz=$(stat -c %s "$f"); sh=$(sha256sum "$f" | cut -d' ' -f1)
  read -r aid asz adg <<< "$(asset_id "$nm")"
  [ -n "${aid:-}" ] || fail_keep "업로드 후 자산 없음: $nm"
  [ "$asz" = "$sz" ] || fail_keep "크기 불일치: $nm 로컬 $sz / 서버 $asz"
  if [ "${LOG80_VERIFY:-download}" = digest ] && [ -n "${adg:-}" ]; then
    [ "$adg" = "sha256:$sh" ] || fail_keep "sha256 불일치(서버 계산): $nm"
  else
    curl -sS -L -o "$TMP/dl" -H "Authorization: Bearer $TOKEN" -H "Accept: application/octet-stream" --retry 3 "$API/repos/$REPO/releases/assets/$aid" \
      || fail_keep "검증 다운로드 실패: $nm"
    [ "$(sha256sum "$TMP/dl" | cut -d' ' -f1)" = "$sh" ] || fail_keep "sha256 불일치(재다운로드): $nm"
    rm -f "$TMP/dl"
  fi
done
URL=$(jget html_url < "$TMP/release.json")
{ echo "uploaded_at=$(date '+%Y-%m-%d %H:%M:%S %z')"; echo "repo=$REPO"; echo "release=$URL"; echo "sha256=$SUM"; echo "size=$SIZE"; } > "$LOGS/$N.upload.txt"
say "업로드 성공·무결성 확인(sha256 ${SUM:0:16}…, ${#UP[@]}개 파일)"
say "Release: $URL"
python3 -I -c 'import json,sys
for a in json.load(open(sys.argv[1]))["assets"]: print("[log80]   " + a["browser_download_url"])' "$TMP/release.json"
say "원본 폴더 유지: $D  (압축본 $A, 기록 $LOGS/$N.upload.txt)"
