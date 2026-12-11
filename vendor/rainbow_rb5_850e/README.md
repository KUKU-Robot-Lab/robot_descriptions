# rainbow_rb5_850e

Rainbow Robotics RB5-850E 원본 URDF·메시. 저장소 전체를 받지 않고 아래 파일만 받았다(2026-12-11).

| 항목 | 값 |
| --- | --- |
| 출처 | https://github.com/RainbowRobotics/rbpodo_ros2 `rbpodo_description/` |
| 커밋 | `5e8294a985e7ce5e20e70564c2681130afc5f502` (main, 2026-06-23) |
| 받은 것 | `robots/rb5_850e.urdf` → `rb5_850e.urdf`, `meshes/rb5_850e/{visual,collision}/` 전부, `rbpodo_description/LICENSE` |
| 라이선스 | Apache-2.0 (`LICENSE` 사본). 저장소 루트에는 LICENSE 가 없고 `rbpodo_description/LICENSE` 만 있다 |

`meshes/rb5_850e/collision/` 의 `rb5_850e.urdf`·`rb5_850e.xml`(MuJoCo)은 원본 폴더에 원래 들어 있던 파일이다. 손대지 않았다.
visual `.dae` 는 `<unit meter="1"/>`, Z_UP 이다.

## RL URDF 에서 바꾼 값

원본 파일은 그대로 두고, `tools/gen_rb5_r5cam_rl.py` 가 `generated/rl/rb5-850e_r5cam_rl.urdf` 를 만들 때 아래만 바꾼다.

| 원본 관절 | 공식 번호 | 원본 한계 | 공식 값 | RL URDF 값 | 출처 |
| --- | --- | --- | --- | --- | --- |
| base (z축) | J1 | ±3.14 rad, 3.14 rad/s | ±360°, 180°/s | ±6.283185 rad, 3.141593 rad/s | 공식 페이지, 매뉴얼 v3.9 p367 |
| shoulder (y축) | J2 | 같음 | ±360°, 180°/s | ±6.283185, 3.141593 | 같음 |
| elbow (y축) | J3 | 같음 | ±165°, 180°/s | ±2.879793, 3.141593 | 같음 |
| wrist1 (y축) | J4 | 같음 | ±360°, 180°/s | ±6.283185, 3.141593 | 같음 |
| wrist2 (z축) | J5 | 같음 | ±360°, 180°/s | ±6.283185, 3.141593 | 같음 |
| wrist3 (y축) | J6 | 같음 | ±360°, 180°/s | ±6.283185, 3.141593 | 같음 |

- effort 는 원본 10(출처 없음)을 버리고 정적 중력 계산으로 다시 정했다. **임시값: 중력 유지 계산 기반, Rainbow 정격 토크 아님(정격 미확인).** 관절별 값은 자산 `README.md` 의 effort 표에 있다.
- 관절 이름과 J 번호 대응은 매뉴얼 p11(Base·Shoulder·Elbow·Wrist 1~3 Joint 순서)과 URDF 체인 순서로 확인했다.
- `ros2_control` 블록(rbpodo 하드웨어 플러그인)은 RL URDF 에서 뺐다. 메시 경로는 `package://` 를 빌드 호스트 절대경로 `file:///home/user/r2s/robot_descriptions/vendor/rainbow_rb5_850e/...` 로 바꿨다.

## 공식 사양과 어긋나는 것

| 항목 | 값 | 비고 |
| --- | --- | --- |
| 도달거리 | 공식 페이지 927.7 mm, 매뉴얼 v3.9 p367 850 mm | URDF 의 0.425 + 0.392 + 0.1107 = 0.9277 m 는 페이지 값과 같다 |
| 손목 3 축 → 플랜지 면 | URDF `tcp_joint` 0.0967 m, 매뉴얼 p13 치수도 94.7 mm(저해상도 그림에서 읽음) | 2 mm 차이 미확인. URDF 값을 그대로 둔다 |
| 가반하중 | 5 kg(두 자료 같음) | |
| 무게 | 22 kg(두 자료 같음). URDF link1~6 질량 합 20.844 kg, link0 은 inertial 없음 | |
| 반복 정밀도 | 공식 페이지 ±0.05 mm, 매뉴얼 ±0.1 mm | 자산에 쓰지 않음 |
