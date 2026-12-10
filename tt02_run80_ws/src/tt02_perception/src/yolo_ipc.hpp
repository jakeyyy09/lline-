// C++ 인식 노드 <-> Python YOLO 사이드카 IPC (JSON 없음).
// 공유메모리: /dev/shm/<name> (사이드카가 생성·크기 지정), 제어: UNIX SOCK_SEQPACKET.
// 요청 1개 = 고정 구조체, 응답 1개 = 고정 구조체. 결과 배열은 공유메모리 고정 위치에 기록.
// 사이드카는 단일 스레드에서 차선 요청을 표지판보다 먼저 처리 (GPU 경합 제거, 차선 우선).
#pragma once
#include <cstdint>

namespace tt02ipc {
constexpr uint32_t kMagic = 0x54543830;   // 'TT80'
constexpr uint32_t kVersion = 1;
constexpr uint64_t kHeader = 4096;
constexpr uint64_t kLaneImg = kHeader;                       // BEV BGR (<= 4 MiB)
constexpr uint64_t kLaneImgMax = 4ull << 20;
constexpr uint64_t kSignImg = kLaneImg + kLaneImgMax;         // 원본 BGR 1280x720 (<= 4 MiB)
constexpr uint64_t kSignImgMax = 4ull << 20;
constexpr uint64_t kLaneMeta = kSignImg + kSignImgMax;        // 인스턴스별 float32 {cls, conf}
constexpr uint32_t kMaxInst = 32;
constexpr uint64_t kLaneMask = kLaneMeta + 4096;              // uint8 마스크 n*mh*mw (0/1)
constexpr uint64_t kLaneMaskMax = 16ull << 20;
constexpr uint64_t kSignRes = kLaneMask + kLaneMaskMax;       // float32 {x1,y1,x2,y2,conf,cls} * n
constexpr uint32_t kMaxBox = 256;
constexpr uint64_t kTotal = kSignRes + 65536;

#pragma pack(push, 1)
struct Request { char type; uint32_t seq; double stamp; uint32_t w, h; };          // type 'L' lane / 'S' sign
struct Reply { char type; uint32_t seq; double stamp; uint32_t n, mh, mw; float infer_ms, wait_ms; int32_t status; };   // status 0 ok
struct Header { uint32_t magic, version; uint64_t total; uint32_t n_lane_names, n_sign_names; char lane_names[1024]; char sign_names[2048]; };
#pragma pack(pop)
}  // namespace tt02ipc
