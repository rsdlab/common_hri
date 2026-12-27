# RoISの仕様定義とROS 2のデータ型マッピング

## 1. データ型のマッピング（コンポーネントプロファイル）

| RoISデータ型 | ROS 2データ型（最終的な型） | 参照するISO規格・属性 | 差異 |
| --- | --- | --- | --- |
| String | `string` | language：ISO 639-1（言語コード） | languageの場合、言語コードの有効値を型のみでは制限できない |
| UnlimitedNatural | `uint64` | — | unlimitedおよびuint64の上限を超える値を表現できない |
| Real | `float64` | — | 数値範囲に制限があり、丸め誤差が生じる場合がある |
| RoIS_Identifier | `string`（code） | code：MD_Identifier.code（ISO 19115、RoIS_Identifierの継承元） | — |
| RLSData | `string[<=1]`（symbolic）<br>`geometry_msgs/PoseStamped[<=1]`（numeric） | numeric：GM_Position（ISO 19107）<br>DirectPosition.coordinateReferenceSystem：SC_CRS（ISO 19111） | elemsは仕様上1件以上だが空配列も表現可能。symbolicとnumericの一方だけを指定する制約を型のみでは表現できない。座標参照系の定義は型に保持されない（frame_idは識別子のみ） |
| Set\<String\> | `string[]` | languages、recognizable_languages、synthesizable_languages：ISO 639-1（言語コード） | 順序なし・重複不可の制約を型のみで指定できない |
| List\<Integer\> | `int64[]` | — | — |
| Set\<RoIS_Identifier\> | 各要素のcode：`string` | code：MD_Identifier.code（ISO 19115、RoIS_Identifierの継承元） | 順序なし・重複不可の制約を型のみで指定できない |
| RLSDataList | 各Dataの位置要素：`string[<=1]`、`geometry_msgs/PoseStamped[<=1]` | RLSDataと同じ | — |

## 2. 多重度のマッピング

| RoIS多重度 | 要素数 | ROS 2での表現 |
| --- | --- | --- |
| 1 | 1 | `T` |
| 0..1 | 0または1 | `T[<=1]` |
| 0..* | 0以上 | `T[]` |
| 1..* | 1以上 | `T[]` |
| n | n | `T[n]` |
| 0..n | 0以上n以下 | `T[<=n]` |
| m..n | m以上n以下 | `T[<=n]` |

## 3. メッセージファイルの設計指針

- 原則としてRoISおよび参照仕様のクラス構造に合わせて、メッセージファイルを分割する。
- 既存のROS 2標準メッセージ型を利用できる場合は、独自型を定義せずに使用する。
- コンポーネント間で共通のパラメータ値のデータ型をParameterValueクラスで定義する。
