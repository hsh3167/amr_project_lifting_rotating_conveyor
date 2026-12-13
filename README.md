# ROVER-X 탑재형 AMR — 공장용 · 식당용 컨셉 설계

클레빌 **ROVER-X**(하부, 4륜 변환조향·자율주행) 위에 **수직 리프트 → 360° 회전 모듈 → 작업 모듈 → RGB-D 카메라**를 올린 로봇의 컨셉 설계입니다. 하부·회전 모듈은 공용이고 리프트 방식(시저 / 중앙 1축 리니어 + 4코너 LM 가이드 / 4축 리니어 초기안) 및 상부 작업 모듈을 바꿔 네 가지 버전을 구성했습니다.

| 버전 | 리프트 / 상부 모듈 | 페이로드 | 작업 높이 |
|---|---|---|---|
| 공장용 시저 (`C0.2`) | 단단 시저 리프트 / 양방향 벨트 컨베이어 + 스토퍼 | 600×400 토트, 최대 50 kg | 컨베이어면 786.6~1168.5 mm |
| **공장용 중앙 리니어 + 4코너 LM (`C0.2-LM`)** | **중앙(+64 mm) 1축 Ø25 볼스크류(750W ×1) + 4코너 2단 HIWIN LM 가이드** / 컨베이어 | 600×400 토트, 최대 50 kg | 컨베이어면 **793.0~1133.0 mm** |
| 공장용 4축 리니어 (`C0.2-LA`, 초기안) | 4축 3단 텔레스코픽 리니어 액추에이터(200W ×4) / 컨베이어 | 600×400 토트, 최대 50 kg | 컨베이어면 795.0~1145.0 mm |
| 식당용 (`R0.1`) | 단단 시저 리프트 / 트레이 서빙 모듈(슬라이딩 덱 + 벨트 푸셔 + 플립 립) | 460×360 트레이 1장, 최대 10 kg | 트레이면 721.6~1103.5 mm |

> ROVER-X 수치 사양은 공개된 것이 없어 **추정값**입니다. 클레빌 자료를 받으면 `params.json`의 `rover` 항목을 바꾸고 아래 빌드를 다시 실행하면 CAD·계산·웹이 모두 갱신됩니다.

## 웹 시뮬레이션

상단 탭으로 **공장용(시저) / 공장용(중앙 리니어 + 4코너 LM) / 공장용(4축 리니어 초기안) / 식당용 / 🧩 3D 분해도**를 전환합니다(숨은 탭은 일시정지, 캐시 무효화용 `↻ 새로고침` 포함). 형상은 CAD에서 내보낸 glTF를 그대로 씁니다.

- **공장용 (시저 `C0.2` / 중앙 리니어+4코너 LM `C0.2-LM` / 4축 리니어 `C0.2-LA`)**: 스테이션 A 수령 → 카메라 검사 → 스테이션 B 배출 자동 미션, 크랩 도킹, 정렬 불일치 시 이송 거부 (리니어 버전 2종은 전 구간 80 mm/s 등속 다단 승강)
- **식당용**: 주방 패스에서 트레이 적재 → 테이블 6개(일반 720~760 / 하이 1050 mm)로 서빙
  - 측면 접근: 모듈 ±90° 회전 → 크랩 접근 → 익스텐션 92 mm → 푸셔로 밀어 놓기
  - 정면 접근: 통로 중앙 제자리회전 → 전진 → 익스텐션 252 mm
  - 레이저 변위센서·카메라로 테이블 높이(+1~+6 mm)·모서리 확인 전에는 밀기 금지, 트레이 적재 시 0.6 m/s·0.3 m/s² 제한(국물 기울기 ≤ 3°)
- **🧩 3D 분해도 (`#exploded`, `web/exploded.html`)**: 4개 버전 전환, 7계층 축·방사 2단계 분해(`모듈 50%` / `상세 100%`), 계층별 단독/투명(X-ray), 조립 가이드선, BOM 검색 및 부품 클릭 상세 인스펙터
- 공통: ROVER-X 6모드 수동 주행, 리프트·회전·모듈 수동 조작, 상부 카메라 PIP, 실시간 무게중심·ZMP·전도 여유, 설계 검토표

- **GitHub Pages 웹 배포**: https://hsh3167.github.io/amr_project_lifting_rotating_conveyor/ (분해도: `#exploded`)

실행(로컬, three.js는 CDN에서 불러오므로 인터넷 필요):
```powershell
python -m http.server 8771
```
→ 저장소 폴더에서 실행한 뒤 http://localhost:8771/web/index.html (중앙 리니어+4코너 LM: `#factory_linear_central`, 4축 리니어: `#factory_linear`, 식당용: `#restaurant`, 3D 분해도: `#exploded`)

## 파일

| 경로 | 내용 |
|---|---|
| [params.json](params.json) | **단일 원본 파라미터** (mm, kg). 리니어는 `linear_central_lift` / `linear_lift`, 식당용은 `serving` 섹션 |
| [cad/geom.py](cad/geom.py), [cad/geom_lm.py](cad/geom_lm.py), [cad/geom_la.py](cad/geom_la.py), [cad/geom_r.py](cad/geom_r.py) | 공용(시저) / 중앙 리니어+LM / 4축 리니어 / 식당용 파생 치수 |
| [cad/build_cad.py](cad/build_cad.py) | 공장용(시저) build123d 조립체 → STEP·glTF·질량·간섭 검사 → `calc.py` 실행 |
| [cad/build_linear_central.py](cad/build_linear_central.py), [cad/build_linear.py](cad/build_linear.py) | 공장용(중앙 리니어+4코너 LM / 4축 리니어) 조립체 → STEP·glTF·간섭 검사(30/27개 자세) → `calc_linear*.py` 실행 |
| [cad/build_restaurant.py](cad/build_restaurant.py) | 식당용 조립체(리프트 등은 공용 재사용) → STEP·glTF·간섭 검사(41개 자세) → `calc_restaurant.py` 실행 |
| [cad/calc.py](cad/calc.py), [cad/calc_linear_central.py](cad/calc_linear_central.py), [cad/calc_linear.py](cad/calc_linear.py), [cad/calc_restaurant.py](cad/calc_restaurant.py) | 설계 계산·검토 → `docs/calc_results*.json`, `web/params*.js` |
| `cad-output/` | 조립체·모듈 STEP, `validation.json` (중앙 리니어+LM `linear_central/`, 4축 리니어 `linear/`, 식당용 `restaurant/`) |
| [web/index.html](web/index.html) | 탭 셸 → [factory.html](web/factory.html) / [factory_linear_central.html](web/factory_linear_central.html) / [factory_linear.html](web/factory_linear.html) / [restaurant.html](web/restaurant.html) / [exploded.html](web/exploded.html) ([quality.js](web/quality.js)) |
| [docs/](docs/) | ROVER-X 공개자료 조사, 컨셉 설계서, **중앙 리니어+4코너 LM·시저·4축 리니어 비교분석**, 계산 결과·질량 |
| [bom/](bom/) | 공장용 시저(`bom_detail.csv`) / 중앙 리니어+4코너 LM(`bom_detail_linear_central.csv`) / 4축 리니어(`bom_detail_linear.csv`) BOM |

## 빌드

[build123d](https://github.com/gumyr/build123d)가 설치된 Python에서:
```powershell
python cad\build_cad.py
python cad\build_linear_central.py
python cad\build_linear.py
python cad\build_restaurant.py
```
계산만 다시 할 때는 `python cad\calc.py`, `python cad\calc_linear_central.py`, `python cad\calc_linear.py`, `python cad\calc_restaurant.py`.

## 주요 구매품 (선정 모델)
`params.json`에 반영. **확정** = 사양 확인 후 치수·질량을 CAD·계산에 적용, **후보** = 사양 일부 미확인(제조사 확인 필요).

| 부위 | 모델 | 상태 |
|---|---|---|
| 리프트 서보 | Kinco SMC80S-0075-30MBK-3DSU (48V 750W, 브레이크, L158) + FD134S | 확정 |
| 회전 서보 | Kinco SMC60S-0020-30MBK-3DSU (48V 200W, 브레이크, L121) | 확정 |
| 리프트 볼스크류 / 지지 | MISUMI BSST2510 (Ø25 리드10 C7, Ca 27.5 kN) / BK20 | 확정 |
| 선회베어링 | JB/T 2300 011.20.250 (외치 m4 z86, H60) | 확정(질량은 추정) |
| 카메라 | Orbbec Gemini 335Le (124×29×50, 220 g, 0.25 m~) | 확정 |
| 익스텐션 LM | HIWIN MGN15H 2열 / 푸셔 보조 MGN9H | 확정 |
| 테이블 감지 | Panasonic HG-C1100-P 레이저 변위센서 ×2 (ToF 대체) | 확정 |
| 립·스토퍼 서보 | ROBOTIS DYNAMIXEL XH430-V350-R | 확정 |
| DC-DC | Mean Well DDR-240C-24 (48→24V) | 확정 |
| 감속기 | Apex Dynamics AB090-010 (리프트) / ABR060-020 (회전) | 후보 |
| 슬립링 | Moflon ME2251 (Ø86, GbE) | 후보 |
| 익스텐션·푸셔 모터 | Nanotec DB42M03 + GP42 | 후보 |
| 푸셔 리니어 모듈 | igus drylin ZLN 계열 | 후보 |
| 컨베이어 드럼모터 | 48V Ø80 표준품 미확인 | 미정 |

## 카메라 거치대 (주행 흔들림 대책)
기존 3030 L형(마스트 + 수평 외팔암)을 골조 FE([cad/frame_fe.py](cad/frame_fe.py), [cad/camera_mount.py](cad/camera_mount.py))로 재평가하면 1차 고유진동수가 9~10 Hz로, 주행 가진 대역(5~15 Hz)과 겹친다. 그래서 다음처럼 바꿨다.

| | 공장용 | 식당용 |
|---|---|---|
| 구조 | 4040 문형 프레임 + 포스트별 전후 3030 대각 브레이스 + 모서리 거셋 + **로컬 3D 4면 클램핑 소켓(M6/M8 볼트 체결)** | 4080 마스트(80=좌우) + 4040 수평암 + 니브레이스 + 전후 브레이스 + **로컬 3D 4면 클램핑 소켓(M6/M8 볼트 체결)** |
| 1차 고유진동수 | 9.4 → **34.8 Hz** | 9.9 → **36.3 Hz** |
| 비상정지 시 카메라 기울기 | 0.060° → 0.0015° | 0.058° → 0.0052° |

기준은 1차 고유진동수 ≥ 30 Hz(가진 대역의 2배 이상)이다. 체결부 회전 강성은 추정값이라 시제품에서 타격 시험(해머 테스트)으로 확인한다. 리프트(시저) 자체의 좌우 흔들림은 이 계산에 포함되지 않는다.

## 웹 렌더링
- three.js WebGL2: 환경광(PMREM), ACES 톤매핑, 부품 이름별 표면 마감(알루미늄·연마강·고무·도장), 외곽선(끄기 가능), 로봇 주변 4K 그림자
- GLB마다 같은 재질끼리 형상을 병합해 드로콜을 줄임(식당용 렌더 1회 43 → 7 ms). 피니언은 링기어 회전에 맞춰 역회전

## 검증 상태
- 계산: 1차 정적·개념 검토(구조 해석 아님). 공장용 시저(`C0.2`) 14항목, **중앙 리니어+4코너 LM(`C0.2-LM`) 16항목**, 4축 리니어(`C0.2-LA`) 15항목, 식당용(`R0.1`) 26항목 — **총 71/71 항목 모두 OK**
- CAD: 네 버전 모두 무효 솔리드 `0`, 최저/최고 자세 및 전 구간 스윕 간섭 `0` (`C0.2`: 171솔리드·31자세, `C0.2-LM`: 207솔리드·30자세, `C0.2-LA`: 168솔리드·27자세, `R0.1`: 161솔리드·41자세)
- 웹: 공장용 3종(시저·중앙 리니어+4코너 LM·4축 리니어), 식당용(`#restaurant`), **3D 분해도(`#exploded`, 콘솔·네트워크 에러 0건)** 브라우저 시각·동작 검증 완료
