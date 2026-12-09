# Leaf-sync audit (read only, 9/12)

Per run, the preprocessing lines "[<cam>] leaf sync: depth-detection stamp gap median X ms, p90 Y ms, within tol Z% (N frames)" in
det.log: min within-tol, share of lines < 50%, first wall time (s from the first leaf-sync line) with within-tol < 50%, max median gap.
Lab: final_v2 S2 x6 (NAS sins_final_v2/lab), EXITCLASS B0/XC x3, LATEUNIQUE B0/LU x3; MOTA = mocap metrics.json 'main'.
CODa: S2 final_v2 dev (5 reps) + unseen (3 reps), selected run (selected.json); MOTA = e3 JSON merged. Per camera on CODa.

## Lab runs

| group | seq | tag | MOTA | min within tol | share < 50% | first drop [s] | max median gap [ms] | ends < 50% |
|---|---|---|---|---|---|---|---|---|
| final_v2 S2 | 1942 | S2 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2 | 98.6 | 94 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1947 | S2 | 97.5 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2 | 87.6 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2 | 93.8 | 96 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1942 | S2r2 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2r2 | 98.6 | 0 | 0.833 | 10.4 | 200.1 | True |
| final_v2 S2 | 1947 | S2r2 | 96.5 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2r2 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2r2 | 87.9 | 96 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2r2 | 93.3 | 95 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1942 | S2r3 | 98.2 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2r3 | 98.4 | 0 | 1.0 | 0.0 | 200.1 | True |
| final_v2 S2 | 1947 | S2r3 | 96.5 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2r3 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2r3 | 97.8 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2r3 | 93.1 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1942 | S2r4 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2r4 | 97.3 | 0 | 0.667 | 20.6 | 200.1 | True |
| final_v2 S2 | 1947 | S2r4 | 95.9 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2r4 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2r4 | 98.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2r4 | 93.6 | 0 | 1.0 | 0.0 | 200.1 | True |
| final_v2 S2 | 1942 | S2r5 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2r5 | 97.7 | 0 | 1.0 | 0.0 | 200.1 | True |
| final_v2 S2 | 1947 | S2r5 | 96.5 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2r5 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2r5 | 98.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2r5 | 93.8 | 88 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1942 | S2r6 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1945 | S2r6 | 99.1 | 70 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1947 | S2r6 | 98.0 | 98 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1949 | S2r6 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1950 | S2r6 | 87.4 | 99 | 0.0 | None | 0.0 | False |
| final_v2 S2 | 1952 | S2r6 | 92.9 | 97 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | B0 | 98.2 | 97 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | B0 | 99.5 | 0 | 1.0 | 0.0 | 200.1 | True |
| exitclass | 1947 | B0 | 95.8 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | B0 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | B0 | 97.3 | 91 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | B0 | 93.3 | 96 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | B0r2 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | B0r2 | 98.2 | 92 | 0.0 | None | 0.0 | False |
| exitclass | 1947 | B0r2 | 96.1 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | B0r2 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | B0r2 | 95.5 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | B0r2 | 93.8 | 92 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | B0r3 | 98.5 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | B0r3 | 96.4 | 0 | 1.0 | 0.0 | 200.1 | True |
| exitclass | 1947 | B0r3 | 96.5 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | B0r3 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | B0r3 | 87.7 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | B0r3 | 93.8 | 90 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | XC | 98.5 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | XC | 98.8 | 0 | 0.833 | 10.5 | 200.1 | True |
| exitclass | 1947 | XC | 96.8 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | XC | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | XC | 86.7 | 92 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | XC | 93.6 | 96 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | XCr2 | 98.5 | 96 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | XCr2 | 98.6 | 91 | 0.0 | None | 0.0 | False |
| exitclass | 1947 | XCr2 | 96.4 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | XCr2 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | XCr2 | 88.1 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | XCr2 | 93.1 | 96 | 0.0 | None | 0.0 | False |
| exitclass | 1942 | XCr3 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| exitclass | 1945 | XCr3 | 98.6 | 94 | 0.0 | None | 0.0 | False |
| exitclass | 1947 | XCr3 | 95.9 | 98 | 0.0 | None | 0.0 | False |
| exitclass | 1949 | XCr3 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1950 | XCr3 | 97.8 | 99 | 0.0 | None | 0.0 | False |
| exitclass | 1952 | XCr3 | 93.1 | 94 | 0.0 | None | 0.0 | False |
| lateunique | 1942 | B0 | 97.9 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | B0 | 98.6 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1947 | B0 | 96.8 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | B0 | 99.7 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | B0 | 87.4 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | B0 | 93.6 | 93 | 0.0 | None | 0.0 | False |
| lateunique | 1942 | B0r2 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | B0r2 | 98.6 | 90 | 0.0 | None | 0.0 | False |
| lateunique | 1947 | B0r2 | 97.0 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | B0r2 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | B0r2 | 87.9 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | B0r2 | 92.9 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1942 | B0r3 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | B0r3 | 98.6 | 93 | 0.0 | None | 0.0 | False |
| lateunique | 1947 | B0r3 | 97.2 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | B0r3 | 99.7 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | B0r3 | 96.6 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | B0r3 | 93.3 | 0 | 0.25 | 30.7 | 200.5 | True |
| lateunique | 1942 | LU | 98.5 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | LU | 98.8 | 0 | 1.0 | 0.0 | 200.3 | True |
| lateunique | 1947 | LU | 95.9 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | LU | 100.0 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | LU | 94.1 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | LU | 93.8 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1942 | LUr2 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | LUr2 | 99.6 | 0 | 0.833 | 10.1 | 200.3 | True |
| lateunique | 1947 | LUr2 | 96.1 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | LUr2 | 98.7 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | LUr2 | 87.7 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | LUr2 | 93.8 | 0 | 1.0 | 0.0 | 200.4 | True |
| lateunique | 1942 | LUr3 | 98.5 | 97 | 0.0 | None | 0.0 | False |
| lateunique | 1945 | LUr3 | 96.1 | 0 | 0.833 | 10.0 | 200.3 | True |
| lateunique | 1947 | LUr3 | 97.4 | 98 | 0.0 | None | 0.0 | False |
| lateunique | 1949 | LUr3 | 100.0 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1950 | LUr3 | 80.4 | 99 | 0.0 | None | 0.0 | False |
| lateunique | 1952 | LUr3 | 93.8 | 94 | 0.0 | None | 0.0 | False |

## Summary

```
{
 "lab all": {
  "runs": 108,
  "low_mota_lt90": [
   "final_v2 S2 S2 1950 87.6",
   "final_v2 S2 S2r2 1950 87.9",
   "final_v2 S2 S2r6 1950 87.4",
   "exitclass B0r3 1950 87.7",
   "exitclass XC 1950 86.7",
   "exitclass XCr2 1950 88.1",
   "lateunique B0 1950 87.4",
   "lateunique B0r2 1950 87.9",
   "lateunique LUr2 1950 87.7",
   "lateunique LUr3 1950 80.4"
  ],
  "desync": [
   "final_v2 S2 S2r2 1945 98.6",
   "final_v2 S2 S2r3 1945 98.4",
   "final_v2 S2 S2r4 1945 97.3",
   "final_v2 S2 S2r4 1952 93.6",
   "final_v2 S2 S2r5 1945 97.7",
   "exitclass B0 1945 99.5",
   "exitclass B0r3 1945 96.4",
   "exitclass XC 1945 98.8",
   "lateunique B0r3 1952 93.3",
   "lateunique LU 1945 98.8",
   "lateunique LUr2 1945 99.6",
   "lateunique LUr2 1952 93.8",
   "lateunique LUr3 1945 96.1"
  ],
  "low_and_desync": 0,
  "low_not_desync": 10,
  "desync_not_low": 13
 },
 "lab 1950": {
  "runs": 18,
  "low_mota_lt90": [
   "final_v2 S2 S2 1950 87.6",
   "final_v2 S2 S2r2 1950 87.9",
   "final_v2 S2 S2r6 1950 87.4",
   "exitclass B0r3 1950 87.7",
   "exitclass XC 1950 86.7",
   "exitclass XCr2 1950 88.1",
   "lateunique B0 1950 87.4",
   "lateunique B0r2 1950 87.9",
   "lateunique LUr2 1950 87.7",
   "lateunique LUr3 1950 80.4"
  ],
  "desync": [],
  "low_and_desync": 0,
  "low_not_desync": 10,
  "desync_not_low": 0
 },
 "coda": {
  "runs": 72,
  "desync_runs": [],
  "min_within_overall": {
   "front_camera": 100,
   "stereo_camera": 96
  }
 }
}
```
