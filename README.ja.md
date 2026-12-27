# QDDstop

**上位AIが応答しなくなったとき、ロボットの手先は停止要求から何mm動くか。**

URDF、関節位置・速度、トルク上限から、指令の遅れ、能動制動、重力に逆らった姿勢保持をシミュレーションします。双腕を含む固定ベースのトルク制御ロボットが対象です。記録したログの各時点で停止要求が出た場合も比較できます。

[![CI](https://github.com/sige0002/qddstop/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/qddstop/actions/workflows/ci.yml)
[デモとソースをダウンロード（ZIP）](https://github.com/sige0002/qddstop/archive/refs/heads/main.zip) · [English](README.md) · [制御則](docs/control.md) · [検証条件](docs/validation.md)

![OpenArm V2 の制動比較](docs/replay.gif)

## OpenArm V2 のシミュレーション結果

左手に450 gの荷物を持ち、停止要求から22 msは直前のトルクが続く想定です。14関節を500 Hzで更新し、各軸の制動による機械的な吸収動力の合計に50 Wの上限を設定しました。

| 応答 | 左手先の最大変位 | 全関節の速度が許容範囲に収まるまで |
| --- | ---: | ---: |
| QDDstop | 53.3 mm | 78 ms、94 msで保持へ移行 |
| 固定ゲインの減衰制御 | 115.5 mm | 468 ms |
| 駆動トルクをゼロにした場合 | 368.6 mm | 198 msで関節速度上限に達して計算打ち切り |

> 研究用の数値実験です。実機の測定値ではありません。能動制動と保持には電源、正常な駆動系、新しいセンサー値が必要です。停電時の落下防止や非常停止、安全認証、衝突回避の機能はありません。モーターへの送信処理も含みません。

## すぐに試す

[ZIP](https://github.com/sige0002/qddstop/archive/refs/heads/main.zip) を展開し、`docs/openarm.html` をブラウザで開くと、オフラインで軌跡とグラフを確認できます。画面をドラッグすると視点を変えられます。

[uv](https://docs.astral.sh/uv/) のある環境なら、次のコマンドで再計算できます。

```sh
uvx --from git+https://github.com/sige0002/qddstop.git qddstop demo --out run
```

Pythonから使う場合は仮想環境でインストールします。Python 3.10以上と、利用環境に対応したPinocchioのバイナリが必要です。

```sh
git clone https://github.com/sige0002/qddstop.git
cd qddstop
python -m pip install .
qddstop demo --out run
qddstop scan run/openarm.json run/brake.csv --stride 25 --out scan
```

- `run/report.html` で制動方式ごとの結果と、速度・応答遅れを変えた48通りの計算を確認できます。4通りは吸収動力の条件を満たせず、2通りでは制御周期内の平均加速度が設定値を超えました。
- `run/openarm.json` でペイロード、慣性、粘性、制動・保持トルクの上限を変更できます。変更後は `qddstop run run/openarm.json --out edited` で計算します。
- `scan/scan.csv` に、ログの25行ごとに停止を要求した場合の結果が入ります。独自ログは `time` 列と各関節の `q.関節名`、`v.関節名` 列をSI単位で用意します。
- `qddstop inspect examples/pendulum.urdf` で関節順とURDFの制約を確認できます。[1軸の設定例](examples/pendulum.json)と[入力仕様](docs/inputs.md)も参照してください。

設定の `substeps`（既定1、最大64）を増やすと、制御周期を変えずに応答遅れを含む各周期の途中でも関節位置と速度を検査します。周期途中の逸脱が見つかると、その時点で計算を打ち切ります。`summary.json` の `end_s` は要求から検出までの秒数、`fault_substep` は最終周期の何分割目で検出したかを示します。分割点の間で生じて解消する逸脱は見逃すことがあります。

## 制御側の扱い

上位AIを監視する処理が `brake.request("policy_timeout")` を呼んだ後、計測値ごとに `brake.step(...)` を実行します。制動中は全関節の連成を考慮して減速度を決めます。低速になった段階で保持目標を固定し、速度が許容範囲に入ったことを確認します。異常時の `tau=None` をゼロトルクとして送信しないでください。復帰には外部での支持と明示的なリセットが必要です。

[ライセンス](LICENSE) · [モデル出典](NOTICE) · [論文・既存実装の調査](docs/research.md)
