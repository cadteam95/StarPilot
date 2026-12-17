# StarPilot NDA Module (`ndad`)

TmapNda / RusiWay(CarrotPilot UDP 7705/7706 프로토콜) 데이터를 수신해 StarPilot `CruiseCeiling` 경로로 **고속도로 과속단속카메라(고정식 + 구간단속)** 및 **과속방지턱** 감속만 수행하는 최소 침습 모듈입니다.

## 구성 파일

- `openpilot/starpilot/nda/state.py`: 소스별 입력 검증, `carState.vEgo` 거리 적분기, `cam_state`/`bump_state` 이중 슬롯 상태머신, 등감속도 프로파일, 통과 해제 지연(-15m / 1.0s), 방지턱 가스 오버라이드
- `openpilot/starpilot/nda/transport.py`: UDP 7705 브로드캐스트(유니캐스트 전환 + 5초 미수신 시 브로드캐스트 복귀), UDP 7706 비동기 수신 스레드
- `openpilot/starpilot/nda/ceiling.py`: `plannerd`용 `sm.alive['ndaState']` + 2초 freshness 체크, SLC `_authority` 패턴 기반 `Authority` 생성, `min(slc, nda)` 결합
- `openpilot/starpilot/nda/ndad.py`: `only_onroad` 20Hz 데몬 (1Hz Params 캐시, `NdaEnabled=0` 시 통신 정지 + `ceilingMps=0` 발행 유지)
- `openpilot/starpilot/nda/tests/test_nda.py`: PC 단위 테스트 (18개 케이스)
- `openpilot/starpilot/nda/tools/send_fake_nda.py`: UDP 7706 테스트 패킷 송신기

## 파라미터 (`common/params_keys.h`)

| 키 | 타입 | 기본값 | 설명 |
|---|---|---:|---|
| `NdaEnabled` | BOOL | `0` | 전체 기능 ON/OFF |
| `NdaDryRun` | BOOL | `1` | `1`이면 `ndaState` 로그만 기록하고 플래너에 미적용 |
| `NdaSpeedCtrlEnd` | INT | `7` | 카메라 통과 여유 시간 (초, 클램프 `[1, 15]`) |
| `NdaSpeedDecelRate` | INT | `100` | 감속률 (`* 0.01 = m/s²`, 기본 `1.0`, 클램프 `[30, 200]`) |
| `NdaSpeedBumpSpeed` | INT | `35` | 방지턱 목표속도 (km/h, 클램프 `[15, 60]`) |
| `NdaSpeedBumpTime` | INT | `1` | 방지턱 여유 시간 (초, 클램프 `[0, 5]`) |
| `NdaSpeedSafetyFactor` | INT | `105` | 카메라/구간 제한속도 보정 (`* 0.01`, 클램프 `[80, 130]`) |

## 1. GitHub 포크 푸시 절차 (PC)

1. GitHub에서 `StarPilotHQ/StarPilot`을 본인 계정으로 Fork 합니다.
2. 이 로컬 저장소(`StarPilot`, 현재 `nda` 브랜치)에 포크 remote를 등록하고 푸시합니다.

```bash
cd StarPilot
git remote add upstream https://github.com/StarPilotHQ/StarPilot.git
git remote set-url origin https://github.com/<본인GitHubID>/StarPilot.git
git push -u origin nda
```

## 2. 콤마 4 기기 전환 및 빌드 절차 (SSH)

StarPilot 업데이터(`starpilot/software/update_sources.py`)는 공식 origin(`StarPilotHQ`)일 때만 공식 리모트를 강제하므로, 포크 origin으로 전환하면 이후 포크의 `nda` 브랜치를 따라갑니다.

### 방법 A: 기존 기기에서 origin 전환 (권장, 설정 유지)

```bash
cd /data/openpilot
git remote set-url origin https://github.com/<본인GitHubID>/StarPilot.git
git fetch origin nda
git checkout -B nda origin/nda
scons -j$(nproc)
sudo reboot
```

> `custom.capnp`, `log.capnp`, `params_keys.h`가 변경되었으므로 최초 전환 시 **`scons` 재빌드가 필수**입니다. 이 `nda` 브랜치에서는 부팅 시 자동 빌드가 실행되도록 `prebuilt` 마커 파일을 제거해 두었습니다.

### 방법 B: 클린 재설치

커스텀 URL 설치 화면에서 `https://github.com/<본인GitHubID>/StarPilot` (브랜치 `nda`)로 설치 후 부팅 완료 시 자동 빌드를 기다립니다.

## 3. 실차 검증 절차

### 사전 네트워크 체크 (아이폰 핫스팟 + 안드로이드 보조폰)

- 콤마 4와 안드로이드 보조폰을 모두 아이폰 핫스팟에 연결합니다.
- 안드로이드 보조폰에서 TmapNda/RusiWay 앱의 **배터리 최적화 제외**를 설정합니다(Doze 모드에서 UDP 7705 브로드캐스트 수신 지연 방지).
- 차량은 StarPilot **Alpha Longitudinal (OP Longitudinal)** 활성화 상태여야 합니다.

### 실차 1단계: Dry-Run (제어 미적용, 로그 검증)

```bash
python3 -c 'from openpilot.common.params import Params; p=Params(); p.put_bool("NdaEnabled", True); p.put_bool("NdaDryRun", True)'
```

- 고속도로 카메라/구간단속 및 일반도로 방지턱 구간을 주행한 뒤 rlog의 `ndaState`를 확인합니다.
- 중점 확인 항목:
  1. `active == True` 및 UDP 연결 안정성 (브로드캐스트의 `navi_http_port=7711`을 앱이 연결 판정에 쓰는지, 발견 실패 여부 포함)
  2. 앱이 `nRoadLimitSpeed`(또는 SDI 키)를 항상 보내는지 (SDI 없는 keepalive 패킷 때문에 슬롯이 유지되는지 확인)
  3. `roadcate` 수신 여부 및 방지턱 감지 여부
  4. 앱 거리 갱신 주기/출렁임 (필요 시 `state.py`의 `ENABLE_DIST_SMOOTHING = True` 전환)
  5. 아이오닉 6 `vCruise` vs `vCruiseCluster` 오차

### 실차 2단계: 실제 감속 적용 (저감속 시작)

```bash
python3 -c 'from openpilot.common.params import Params; p=Params(); p.put("NdaSpeedDecelRate", 80); p.put_bool("NdaDryRun", False)'
```

- HUD에 ceiling 숫자가 표시되지 않으므로, 초기 주행 시 `NdaSpeedDecelRate=80` (`0.8 m/s²`)로 완만하게 검증한 뒤 필요에 따라 `100`으로 올립니다.
- 즉시 비활성화(안전 복귀):

```bash
python3 -c 'from openpilot.common.params import Params; Params().put_bool("NdaEnabled", False)'
```

## 4. 기기(Linux) 추가 검증 명령

```bash
# 단위 테스트
PYTHONPATH=/data/openpilot python3 -m unittest discover -s /data/openpilot/openpilot/starpilot/nda/tests -v

# process_replay plannerd 회귀 확인 (기존 로그에 ndaState 미존재 시 안전 통과)
pytest /data/openpilot/openpilot/selfdrive/test/process_replay/test_processes.py -k plannerd
```

## 5. StarPilot `stable` 업데이트 머지 / 리베이스 체크리스트

```bash
git fetch upstream stable
git checkout nda
git rebase upstream/stable
```

- **필수 확인**:
  1. `openpilot/cereal/log.capnp`의 `Event` union에서 `@154`를 upstream이 신규 필드로 선점했는지 반드시 확인하세요. 충돌 시 더 뒤의 빈 ordinal로 이동하고 `scons` 재빌드가 필요합니다.
  2. `stable`에 커밋된 `prebuilt` 파일이 리베이스/머지 시 다시 살아나지 않았는지 확인하세요 (`prebuilt`가 있으면 부팅 시 `./build.py`가 건너뛰어집니다).
