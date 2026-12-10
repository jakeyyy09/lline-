// numpy 동작을 맞추기 위한 소형 수치 함수 (원본 Python 결과와의 회귀 비교용).
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "tt02_core/common.hpp"

namespace tt02 {
inline double py_mod(double a, double b) { double r = std::fmod(a, b); return (r < 0) ? r + b : r; }
inline std::vector<double> np_arange(double a, double b, double step) {
  std::vector<double> out; if (!(step > 0) || b <= a) return out;
  size_t n = size_t(std::ceil((b - a) / step));
  out.reserve(n); for (size_t i = 0; i < n; ++i) out.push_back(a + i * step);
  return out;
}
inline std::vector<double> np_linspace(double a, double b, int n) {
  std::vector<double> out(n); if (n == 1) { out[0] = a; return out; }
  double step = (b - a) / (n - 1);
  for (int i = 0; i < n; ++i) out[i] = a + i * step;
  if (n > 1) out[n - 1] = b;
  return out;
}
inline double np_interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
  size_t n = xp.size(); if (!n) return kNaN;
  if (x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  size_t j = size_t(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin()) - 1;
  double d = xp[j + 1] - xp[j];
  if (d == 0) return fp[j + 1];
  return fp[j] + (x - xp[j]) * (fp[j + 1] - fp[j]) / d;
}
// left/right 지정 (밖이면 NaN) 버전
inline double np_interp_nan(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
  if (xp.empty() || x < xp.front() || x > xp.back()) return kNaN;
  return np_interp(x, xp, fp);
}
inline double np_percentile(std::vector<double> a, double q) {
  if (a.empty()) return kNaN;
  std::sort(a.begin(), a.end());
  double x = q / 100. * (a.size() - 1); size_t i = size_t(std::floor(x));
  if (i + 1 >= a.size()) return a.back();
  return a[i] + (x - i) * (a[i + 1] - a[i]);
}
inline double np_median(std::vector<double> a) { return np_percentile(std::move(a), 50.); }
inline std::vector<double> np_unwrap(std::vector<double> h) {
  for (size_t i = 1; i < h.size(); ++i) {
    double d = h[i] - h[i - 1], dd = py_mod(d + kPi, 2 * kPi) - kPi;
    if (dd == -kPi && d > 0) dd = kPi;
    double corr = (std::abs(d) < kPi) ? 0. : dd - d;
    for (size_t j = i; j < h.size(); ++j) h[j] += corr;
  }
  return h;
}
// 최소제곱 다항식 (deg 1, 2). 반환: 높은 차수부터 (numpy polyfit 규약).
inline std::vector<double> np_polyfit(const std::vector<double>& x, const std::vector<double>& y, int deg) {
  int m = deg + 1; double A[3][3] = {{0}}, b[3] = {0};
  // 중심화로 수치 안정
  double mx = 0; for (double v : x) mx += v; mx /= std::max<size_t>(1, x.size());
  for (size_t i = 0; i < x.size(); ++i) {
    double p[3] = {1, x[i] - mx, (x[i] - mx) * (x[i] - mx)};
    for (int r = 0; r < m; ++r) { b[r] += p[r] * y[i]; for (int c = 0; c < m; ++c) A[r][c] += p[r] * p[c]; }
  }
  // 가우스 소거
  double c[3] = {0, 0, 0};
  for (int i = 0; i < m; ++i) {
    int piv = i; for (int r = i + 1; r < m; ++r) if (std::abs(A[r][i]) > std::abs(A[piv][i])) piv = r;
    std::swap(A[i], A[piv]); std::swap(b[i], b[piv]);
    if (std::abs(A[i][i]) < 1e-15) return std::vector<double>(m, kNaN);
    for (int r = i + 1; r < m; ++r) { double f = A[r][i] / A[i][i]; for (int cc = i; cc < m; ++cc) A[r][cc] -= f * A[i][cc]; b[r] -= f * b[i]; }
  }
  for (int i = m - 1; i >= 0; --i) { double s = b[i]; for (int cc = i + 1; cc < m; ++cc) s -= A[i][cc] * c[cc]; c[i] = s / A[i][i]; }
  // 비중심 계수로 변환
  if (deg == 1) return {c[1], c[0] - c[1] * mx};
  return {c[2], c[1] - 2 * c[2] * mx, c[0] - c[1] * mx + c[2] * mx * mx};
}
}  // namespace tt02
