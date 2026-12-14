# 全20機能 拡張タスクリスト

## 環境・準備
- [x] `YukkuriMovieMaker.Generator` サブモジュールの初期化
- [x] `C:\YMM4\` 参照でのベースラインビルド確認（0エラー・0警告）
- [x] 設計ドキュメント（`task.md`・`implementation_plan.md`）の作成

## フェーズ1: 剛体・基本演出
- [x] 初速度・初期角速度の指定（`PhysicsEffect`, `BodyParameters`, `PhysicsWorld.Spawn`）
- [x] 衝突フィルター / グループ（`CollisionGroup`, `CollideSameGroup`, `CollideOtherGroups`）
- [x] 材質プリセット（`MaterialPreset`: カスタム・ゴム・氷・鉄・木・スーパーボール・羽毛）
- [x] 衝撃波・爆発エフェクト（`PhysicsImpulseEffect`, `AreaKind.Impulse`, `PhysicsWorld.Areas.cs`）
- [x] フェーズ1 ビルド検証（0警告・0エラー）

## フェーズ2: ジョイントの進化
- [x] スライダージョイント（`JointType.Slider`、1軸拘束・範囲制限・モーター）
- [x] ヒンジのモーター駆動（`EnableMotor`, `MotorSpeed`, `MaxMotorForce`）
- [x] ヒンジの角度制限（`EnableLimit`, `LowerLimit`, `UpperLimit`）
- [x] 破断するジョイント（`BreakForce`, `BrokenJoints` のスナップショット保存対応）
- [x] ジョイントの見た目強化（`JointLineStyle`: 直線・ばね・鎖・たるみロープ）
- [x] フェーズ2 ビルド検証（0警告・0エラー）

## フェーズ3: エリア・トリガーの拡張
- [x] 渦・ブラックホールエリア（`AreaKind.Vortex` / `FlowKind.Vortex`）
- [x] 重力変更・無重力エリア（`AreaKind.GravityZone` / `FlowKind.GravityZone`）
- [x] ベルトコンベアエリア（`AreaKind.Conveyor` / `FlowKind.Conveyor`）
- [x] 高反発トランポリン / 粘着エリア（`AreaKind.SurfaceZone` / `FlowKind.SurfaceZone`）
- [x] 物体同士の衝突イベント連動（`CollisionTriggerName`, `CollisionThreshold`, `TriggerReactionEffect` 連携）
- [x] フェーズ3 ビルド検証（0警告・0エラー）

## フェーズ4: 高度な物理表現
- [x] 破壊・粉砕（`ShapeFracturer` ボロノイ/格子分割、衝撃/フレーム発火、飛散）
- [x] ソフトボディ（`BodyType.SoftBody`、形状記憶＋バネ格子変形・描画）
- [x] エミッター（連続生成・拡散角・速度ばらつき・寿命・最大個数）
- [x] 軌跡描画（トレイル：過去フレーム履歴からの太さ・フェード付きポリライン描画）
- [x] フェーズ4 ビルド検証（0警告・0エラー）

## フェーズ5: 制作支援
- [x] デバッグ可視化オーバーレイ（コライダー輪郭・重心・速度ベクトル・ジョイントアンカー描画）
- [x] 物理キャッシュ固定（ベイク：メモリキャッシュ固定およびJSONファイル書き出し/読み込み）
- [x] 最終ビルド検証と `walkthrough.md` の作成
