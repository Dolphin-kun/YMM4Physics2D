# YMM4Physics2D 全20機能 拡張実装計画

## 概要
既存の `YMM4Physics2D`（剛体・液体・ジョイント・エリア・トリガー・ワールド設定）のアーキテクチャ・決定論性・スナップショット機構・多言語リソース（`Texts.csv`）を活かし、提案した全5カテゴリ・20機能を段階的に実装する。

## 設計原則
1. **後方互換性**: 既存プロジェクトのデフォルト設定では従来の挙動と完全に一致させる。
2. **決定論性とスナップショット対応**: 破断ジョイント・破壊状態・ソフトボディ変形・エミッター生成・衝突トリガー発火など、シミュレーション途中の状態は `WorldSnapshot` に保存・復元し、シークバー移動時にも破綻しないようにする。
3. **多言語リソース**: 新規のUI項目・説明文はすべて `YMM4Physics2D/Texts.csv` に追加し、`YukkuriMovieMaker.Generator` による自動生成を利用する。

---

## フェーズ1: 剛体・基本演出
1. **初速度・初期角速度**
   - `PhysicsEffect`: `InitialSpeed`, `InitialAngle`, `InitialAngularVelocity`（`Animation`）を追加。
   - `BodyParameters`: `InitialVelocity`, `InitialAngularVelocity` を追加し、`PhysicsWorld.Spawn` で `Dynamic` ボディに初期速度を設定。
2. **衝突フィルター（グループ）**
   - `PhysicsEffect`: `CollisionGroup` (0〜8), `CollideSameGroup`, `CollideOtherGroups` を追加。
   - `TrackSettings` / `BodyTrack` / `RigidBody`: フィルタ情報を保持し、`PhysicsWorld.IsCollisionDisabled` で判定（壁は常に衝突）。
3. **材質プリセット**
   - `PhysicsEffect`: `MaterialPreset` (`Custom`, `Rubber`, `Ice`, `Iron`, `Wood`, `SuperBall`, `Feather`) を追加。選択時に `Mass`, `Restitution`, `Friction`, `LinearDamping`, `AngularDamping` の基準値を自動設定。
4. **衝撃波・爆発**
   - `YMM4Physics2D.Areas/PhysicsImpulseEffect.cs`: 新規ビデオエフェクト「物理衝撃波」を追加。
   - `AreaKind.Impulse` を追加し、指定フレーム（および任意の間隔）で範囲内の剛体・液体に放射状（爆発/吸引/一方向）のインパルスと回転力を適用。

## フェーズ2: ジョイントの進化
5. **スライダージョイント (`JointType.Slider`)**: 1軸方向にのみ移動を許し、垂直方向と回転を拘束。
6. **ヒンジ / スライダーのモーター駆動**: `EnableMotor`, `MotorSpeed`, `MaxMotorForce` を `JointDefinition` / `JointEffect` に追加。
7. **角度・スライド範囲制限**: `EnableLimit`, `LowerLimit`, `UpperLimit` を追加し、速度拘束と位置補正を実装。
8. **破断するジョイント**: `BreakForce` を追加。ソルバーの蓄積インパルスが `BreakForce * subDelta` を超えると破断し、`BodyTrack` / `WorldSnapshot` に破断状態を記録。
9. **ジョイントの見た目強化**: `JointLineStyle` (`Solid`, `Spring`, `Chain`, `Rope`) を追加し、`RigidBodyController.DrawJointLines` で Direct2D のパス描画・破線スタイルにより描画。

## フェーズ3: エリア・トリガーの拡張
10. **渦・ブラックホールエリア (`AreaKind.Vortex`)**: 中心への吸引/反発力と接線方向の回転力を適用。
11. **重力変更・無重力エリア (`AreaKind.GravityZone`)**: 範囲内でのみワールド重力を打ち消し、指定重力（0で無重力）を適用。
12. **ベルトコンベアエリア (`AreaKind.Conveyor`)**: 範囲内の物体に指定方向への表面目標速度を付与。
13. **高反発トランポリン / 粘着エリア (`AreaKind.SurfaceZone`)**: 範囲内の物体の反発・摩擦・減衰を一時的にオーバーライド。
14. **物体同士の衝突イベント連動**: `PhysicsEffect` に `CollisionTriggerName`, `CollisionThreshold` を追加。接触ソルバーでしきい値以上の衝突が起きたフレームを記録し、`TriggerReactionEffect` がそのままトリガー名で反応できるようにする。

## フェーズ4: 高度な物理表現
15. **破壊・粉砕（Shatter / Fracture）**:
    - `YMM4Physics2D.Core/Shapes/ShapeFracturer.cs` を新設し、ボロノイ分割または格子分割で `ShapeVersion` を多角形クリッピングにより複数 `ShapeComponent` に分割。
    - 衝撃しきい値または強制破壊フレームで破片剛体へ切り替え、既存の `IsSeparate` マスク・アトラス描画パイプラインで各破片を描画。
16. **ソフトボディ（軟体・ぷにぷに）**:
    - `BodyType.SoftBody` を追加。`PhysicsWorld.SoftBody.cs` と `RigidBodyController.SoftBody.cs` を新設。
    - 形状領域を覆う格子質点メッシュを生成し、構造バネ・せん断バネ・形状記憶復元力でシミュレーション。描画時は各格子セルを変形クワッド/三角形アフィン変換でレンダリング。
17. **エミッター（連続生成）**:
    - `PhysicsEffect` に `IsEmitterEnabled`, `EmitRate`, `MaxEmitCount`, `EmitSpreadAngle`, `EmitSpeedVariance`, `EmitLifetime` を追加。
    - `PhysicsWorld` で一定間隔ごとに決定論的PRNGで剛体クローンを `track.Bodies` に生成・寿命管理し、`RigidBodyController` で全インスタンスを描画。
18. **軌跡描画（トレイル）**:
    - `PhysicsEffect` に `IsTrailEnabled`, `TrailLength`, `TrailWidth`, `TrailColor`, `TrailFade` を追加。
    - `RigidBodyController` で `GetPoseHistory` から過去位置を取得し、フェード・テーパー付きポリラインを物体背面に描画。

## フェーズ5: 制作支援
19. **デバッグ可視化オーバーレイ**:
    - `PhysicsEffect` に `ShowDebugOverlay` を追加。`TrackFrameResult` にデバッグジオメトリ情報（コライダー輪郭・重心・速度ベクトル・接触点）を格納し、`RigidBodyController` でオーバーレイ描画。
20. **物理キャッシュ固定（ベイク）**:
    - `PhysicsEffect` に `BakeMode` (`Off`, `LockCache`, `ExportJson`, `ImportJson`) および `BakeFilePath` を追加。
    - `LockCache` 時はトラックの計算済みフレーム記録を固定キャッシュとして保持・再生し、JSON書き出し/読み込みにも対応。
