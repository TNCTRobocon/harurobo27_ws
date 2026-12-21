# target_gui

タッチパネル向けの電流・目標距離設定GUIです。電流と目標距離のボタンは次回の動作に使う設定値を更新し、「CANCEL」「RESET」はそれぞれshoot_beltの停止処理・原点初期化処理へ命令を送ります。

## 画面レイアウト

画面上部の操作領域は左・中央・右の3列構成です。左列に「高」「中」「低」「移動」を縦に並べ、左下に「補正+m」「補正-m」を横並びに配置し、中央列は上側が「CANCEL」、下側が「RESET」、右側は上段を「UP[A]」「UP[m]」、下段を「DOWN[A]」「DOWN[m]」の2列に分割します。画面下部の表示領域は指示電流・状態・目標距離の3列です。

- 左側の「高」「中」「低」ボタン：それぞれ `manual_bucket_1_current_a`、`manual_bucket_2_current_a`、`manual_bucket_3_current_a` の値を設定（値は `shoot_belt/config/shoot_belt.yaml` で設定）
- 左側の「移動」ボタン：「低」と同じ設定更新処理で `manual_move_current_a` の値を設定（値は `shoot_belt/config/shoot_belt.yaml` で設定）
- 左下の「補正+m」「補正-m」ボタン：shoot_beltの距離校正モデルに対して、全電流グループの平均距離を設定幅だけ一括加算・減算
- 「UP[A]」「DOWN[A]」：shoot_beltの電流設定サービスを使用し、次回の電流を設定幅だけ増減
- 「UP[m]」「DOWN[m]」：shoot_beltの目標距離設定サービスを使用し、目標距離を0.05 mずつ増減
- 中央列上側の「CANCEL」ボタン：`/shoot_belt/stop` (`std_msgs/msg/Empty`) をpublishし、shoot_beltの既存停止処理でブレーキモード3・電流指令0 Aを要求
- 中央列下側の「RESET」ボタン：`/shoot_belt/reset_origin` (`std_srvs/srv/Trigger`) のみを実行。shoot_beltから成功応答を受け取った場合に `COMPLETE`、失敗応答または通信エラーの場合に `FAILED` / `SERVICE ERROR` を表示。belt_reloadには接続しない
- 画面下部：左から現在の電流設定値、shoot_beltの状態、目標距離を表示

状態表示は shoot_belt の /shoot_belt/operation_state (std_msgs/msg/UInt8) を使用します。状態コードは0=ERROR、1=RUNNING、2=READY、3=CANCELLED、4=RESETTING、5=RESET_FAILED、6=RESET_REQUIREDです。RESETは0 / 3 / 5 / 6でのみ有効です。1 / 2 / 4では無効で、特にRESETTING中はshoot_belt側の原点復帰完了または失敗状態へ遷移するまで押せません。状態通知が operation_state_timeout_sec 秒以上途絶えた場合は NO LINK を表示し、RESET・電流設定・距離モデル補正を無効化します。

表示する電流値は実測電流ではなく、次回のアクションに使う設定値です。目標距離も同様に次回のアクション用設定値です。UP[A]/DOWN[A]とUP[m]/DOWN[m]はそれぞれ別のshoot_beltサービスを呼び、モーターへの指令は送信しません。CANCEL/RESETはshoot_beltへ独立したROS命令を送信します。RESETはshoot_beltのサービス応答だけで完了判定し、belt_reloadのActionサーバー・トピック・CAN処理には一切依存しません。原点初期化中はshoot_beltの状態がRESETTING (4) となり、初期化成功後はREADY (2)、失敗後はRESET_FAILED (5) に遷移します。起動直後はRESET_REQUIRED (6) となり、GUIからRESETを実行できます。

## 起動

まず SocketCAN と shoot_belt を起動してください。GUI はモーターの CAN フレームを直接送らず、/shoot_belt/manual_current と /shoot_belt/target_distance サービスを通じて設定変更を要求します。

実行するコマンド:

    # 端末1・2: 既存の ros2_socketcan sender/receiver を起動
    # 端末3:
    source /opt/ros/jazzy/setup.bash
    cd ~/ros2_ws
    colcon build --packages-up-to target_gui --symlink-install
    source install/setup.bash
    ros2 launch shoot_belt shoot_belt.launch.py

    # 端末4:
    source /opt/ros/jazzy/setup.bash
    source ~/ros2_ws/install/setup.bash
    ros2 launch target_gui target_gui.launch.py

GUI の full_screen は config/target_gui.yaml で変更できます。Esc で終了、F11 で全画面を切り替えます。

## 設定

増減幅と制限は shoot_belt/config/shoot_belt.yaml にあります。

    manual_fixed_bucket_current_a: 1.0
    manual_current_step_a: 1.0
    manual_min_current_a: 0.1
    manual_max_current_a: 10.0

これらは初期設定例です。manual_max_current_a を含む上下限は、実際のモーター、VESC、電源、伝達機構の許容値を確認してから設定してください。現在の上限値 10 A が実機で安全であることを保証するものではありません。

## 通信

- サービス /shoot_belt/manual_current (shoot_belt/srv/ManualCurrent)：電流設定値の変更のみ
- サービス /shoot_belt/target_distance (shoot_belt/srv/TargetDistance)：目標距離のSET / INCREASE / DECREASE
- サービス /shoot_belt/distance_model_correction (shoot_belt/srv/DistanceModelCorrection)：校正モデルの全平均距離を一括補正
- トピック /shoot_belt/target_distance_state (std_msgs/msg/Float64, transient-local)：目標距離設定値 [m]
- サービス /shoot_belt/reset_origin (std_srvs/srv/Trigger)：原点初期化要求。応答は初期化の成功・失敗と理由
- トピック /shoot_belt/stop (std_msgs/msg/Empty)：ブレーキ・停止要求
- 状態トピック /shoot_belt/manual_current_state (std_msgs/msg/Float32, transient-local)：電流設定値
- 補正量トピック /shoot_belt/manual_current_offset (std_msgs/msg/Float32, transient-local)：UP/DOWN補正量。電流表示の直下に符号付き数値（例: +1.0）で表示
- 電流・目標距離の設定値変更時にモーターの制御モード・CAN指令には触れません。シーケンス実行中に変更しても、実行中のアクションはAction受付時に固定した電流値・目標距離を使い、変更後の設定は次回以降のアクションに反映します。
- 目標距離の初期値は3.0 m、範囲は1.0～8.0 m、変更幅は0.05 mです。値はshoot_belt側が保持し、GUIは状態トピックから表示値を受信します。距離校正モデルを使った電流算出はshoot_belt側で行います。

## 距離モデル補正

「補正+m」「補正-m」は distance_model_correction_step_m [m]（shoot_belt/config/shoot_belt.yamlで設定）ずつ、校正CSVから計算した全電流グループの平均距離を平行移動します。補正はshoot_beltのメモリ上だけに適用し、元の summary.csv は変更しません。累積補正量はノード再起動で0 mに戻ります。距離モデルモード中は現在の目標距離に対する電流設定値を再計算します。固定電流設定中はその設定値を維持し、補正済みモデルは次に距離モデルモードを選択したときに使います。補正後に現在の目標距離が校正範囲外になる場合、補正を拒否して元のモデルを維持します。

RESETは shoot_belt の /shoot_belt/reset_origin (std_srvs/srv/Trigger) のみを呼び出し、shoot_beltの応答だけで成功・失敗を判定します。belt_reloadパッケージやActionサーバーを起動する必要はありません。
