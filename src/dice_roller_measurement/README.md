# dice_roller_measurement

ROS 2 Jazzyの独立計測パッケージです。既存の `dice_roller` の制御処理・アクション定義・CAN送信処理は変更しません。CLIからのアクション送信方法もそのまま使用できます。

## 計測対象

- `/dice_roller/execute` のアクション状態・フィードバック
- `/dice_roller/expand` のアクション状態・フィードバック
- `/can_tx` のCAN ID `0x1A0`（回転）、`0x1A1`（昇降）、`0x1A2`（把持）
- `/can_rx` のCAN ID `0x2A0`（回転角度）、`0x2A1`（昇降位置）、`0x2A2`（把持状態）

アクション状態はGoal UUIDで管理し、同じアクションのフィードバックとCANイベントを1つのイベントCSVにまとめます。

## 計測値

`summary.csv` にアクションごとの集計を1行保存します。成功・中断・キャンセル・計測ノード終了時の未完了を区別します。

各アクションのイベントCSVには、フェーズ遷移、CAN TX/RXの各フレーム、軸の目標値、フィードバック変化開始、許容誤差内に入った最初の受信時刻を記録します。summary.csvにはEXECUTEの把持・待機・昇降・回転・追加動作などのフェーズ別時間も出力します。

- アクション所要時間：アクション状態を最初に観測した時刻から終了状態を観測した時刻
- 受理から終了まで：ACCEPTED状態を観測した時刻から終了状態を観測した時刻
- 軸の動作開始：CAN目標値送信後、フィードバックが基準値から設定した閾値以上変化した最初の時刻
- 目標到達：フィードバックが実行中の `dice_roller` の許容誤差内に入った最初の受信時刻

時刻はローカル日時（system clock）と経過時間計算用の単調時計（steady clock）を保存します。経過時間の計算にはsteady clockを使用します。CAN TX/RXのイベント時刻にはフレームの `header.stamp` を使い、コールバックの滞留時間を動作遅延に含めないようにします。CSV書き込みは専用ワーカースレッドで行い、アクション終了後も設定した猶予時間だけCAN受信を継続してからファイルを閉じます。イベントCSVには `callback_delay_ms` と `timestamp_source` も記録します。

### 計測上の注意

計測ノードはアクションの状態・フィードバックを外部から観測します。そのため、アクション開始・終了の時刻はCLIが送信・応答を受け取った厳密な時刻ではなく、計測ノードが状態変化を受信した時刻です。

CAN RXの「動作開始」と「許容誤差内」は受信フレームの `header.stamp` に基づく観測時刻です。制御ノード内部の判定時刻と、CANバス上の物理送受信時刻を直接示すものではありません。アクション状態・フィードバックにはヘッダー時刻がないため、計測ノードのコールバック受信時刻を使用します。イベントCSVの行番号はコールバック処理順であり、イベント発生時刻順とは限らないため、時系列解析では `steady_time_ns` で並べ替えてください。

## ビルド

```bash
cd ~/harurobo27_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to dice_roller_measurement
source install/setup.bash
```

## 起動

CANブリッジと `dice_roller` を起動した後、別ターミナルで計測ノードを起動します。

```bash
ros2 launch dice_roller_measurement measurement.launch.py
```

その後、従来どおりCLIからアクションを送信します。

```bash
ros2 action send_goal /dice_roller/execute dice_roller/action/Execute "{}" --feedback
ros2 action send_goal /dice_roller/expand dice_roller/action/Expand "{}" --feedback
```

## 保存先

既定の保存先：

```text
~/.ros/dice_roller_measurement/
├── summary.csv
└── events/
    ├── execute_<日時>_<UUID>.csv
    └── expand_<日時>_<UUID>.csv
```

保存先、トピック名、動作開始検出閾値、制御ノードが起動していない場合の許容誤差代替値、CANタイムスタンプの妥当性判定範囲、アクション終了後の記録猶予時間は `config/measurement.yaml` から変更できます。

`rotation_tolerance_deg` と `lift_position_tolerance_mm` は、起動中の `/dice_roller_node` から取得します。取得できない場合はYAML内の代替値を使用します。
