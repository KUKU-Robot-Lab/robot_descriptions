# rb5-850e_r5cam_rl (초안, 2026-12-11)

RB5-850E 팔 끝에 툴 플랜지, 렌즈 브래킷, EOS R5 + RF24-105mm F2.8 L IS USM Z + PZ-E2 를 고정한 RL 용 로봇 자산이다. Isaac Sim 5.1(PhysX) Digital Twin 용이고 base 는 고정한다. 폴더 구조는 `~/r2s/robot_descriptions` 루트와 같다. 옮기는 법과 `build_usd.py` 변경은 `build_usd_patch.md` 에 있다.

다시 만들기: `python3 tools/gen_rb5_r5cam_rl.py`. 확인: `python3 tools/test_rb5_r5cam_rl.py`.
STEP → STL 은 arm5080 build123d 로 `tools/step2stl_build123d.py tool_flange_con rf1535_2` 를 돌렸다.

## 링크 트리

```
link0 -base- link1 -shoulder- link2 -elbow- link3 -wrist1- link4 -wrist2- link5 -wrist3- link6 -tcp_joint- tcp
tcp -tool_flange_joint- tool_flange
tool_flange ─ lens_mount (rf1535_2)
            ├ camera_body ─ camera_sensor
            ├ camera_lens ─ camera_optical
            └ camera_pze2
```

움직이는 관절은 6개다(`base, shoulder, elbow, wrist1, wrist2, wrist3`, 원본 rbpodo 이름 그대로). 관절 한계와 출처는 `vendor/rainbow_rb5_850e/README.md`, 조립 맞춤은 `vendor/studiolab_camera_mount/README.md` 에 있다.

## 관절 effort

**임시값: 중력 유지 계산 기반, Rainbow 정격 토크 아님(정격 미확인).**

`gravity_torque_bounds()` 는 관절마다 그 뒤의 링크(툴 포함)를 모두 수평으로 펴 놓은 경우의 정적 중력 토크를 구한다. 링크 i 의 팔 길이는 관절 원점에서 다음 구동 관절 원점들을 거쳐 링크 i 무게중심까지 이은 강체 구간 길이의 합이다. 상한은 g × Σ mᵢ·rᵢ 다(g = 9.81). 관절 축 방향은 따지지 않는다. effort 는 올림(2 × 상한, 10 N·m 단위)이다. base(J1) 는 고정된 직립 베이스에서 축이 연직이라 실제 중력 부하가 없으므로 shoulder 값을 그대로 쓴다.

| 관절 | 공식 | 최악 중력 토크 (N·m) | effort (N·m) |
| --- | --- | --- | --- |
| base | J1 | 106.70 (연직 축이라 의미 없음) | 220 (shoulder 값) |
| shoulder | J2 | 105.28 | 220 |
| elbow | J3 | 42.49 | 90 |
| wrist1 | J4 | 13.20 | 30 |
| wrist2 | J5 | 5.29 | 20 |
| wrist3 | J6 | 4.92 | 10 |

계산 시험은 `test_gravity_torque_two_link` 이다. 2링크 손계산(shoulder = (2·0.5 + 1·1.3)·g, elbow = 0.3·g)과 비교한다. `test_urdf_effort_matches_gravity_rule` 은 URDF 의 effort 가 이 규칙과 같은지 본다.

## 부품

| 링크 | 형상 | 치수 | 질량 | 출처 | 임시 여부 |
| --- | --- | --- | --- | --- | --- |
| tool_flange | STL | Ø63×10 원판 + 24×5 팔, 길이 201 mm | 0.1096 kg | STEP 부피 × 2700 | 재질 가정 |
| lens_mount | STL | 링 Ø82/Ø92×16, 높이 70, 발 78 | 0.1054 kg | STEP 부피 × 2700 | 재질 가정 |
| camera_body | 상자 | 138.5×97.5×88.0 mm | 0.738 kg | 지시값 | 임시 형상 |
| camera_lens | 겉모습은 OBJ(`rf24105_f28_z.obj`), 충돌·관성은 단차 원기둥 3개 | Ø88.5 / 고정 구간 Ø82×40.2 / Ø88.5, 전체 199 mm | 1.330 kg(균일 밀도) | 지시값, 겉모습은 공개 사진 추정 | 임시 형상. 고정 구간 지름은 브래킷 링 안지름으로 가정(`vendor/studiolab_camera_mount/README.md`) |
| camera_pze2 | 상자 | 105×81×60 mm, 렌즈 왼쪽(촬영자 기준) | 0.155 kg | 지시값 | 임시 형상·위치 |
| camera_optical | 프레임 | 렌즈 앞면 중심, REP-103 optical | - | | |
| camera_sensor | 프레임 | 마운트 면 뒤 20 mm | - | | 임시 |

툴 쪽(tcp 뒤) 질량 합은 2.4379 kg 으로 가반 5 kg 의 48.8 % 다(여유 2.562 kg). 퀵릴리스 플레이트는 빠져 있다. 툴 무게중심은 tool_flange 좌표 (4.7, -92.2, 66.0) mm 로, 플랜지 축에서 옆으로 92 mm, 플랜지 면에서 66 mm 나가 있다.

## 영 자세 순기구학 (link0 기준, m)

| 프레임 | 위치 | 자세(열 = x, y, z 축) |
| --- | --- | --- |
| tcp | (0, -0.2074, 1.0969) | 단위행렬 |
| camera_sensor | (0, -0.2774, 1.0729) | x = -X, y = +Y, z = -Z |
| camera_optical | (0, -0.2774, 0.8539) | x = -X, y = +Y, z = -Z (영 자세에서 아래를 본다) |

도달거리 점검: 0.425 + 0.392 + 0.1107 = 0.9277 m 로 공식 페이지 927.7 mm 와 같다.
