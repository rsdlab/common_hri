# コントリビューションガイド

このリポジトリに変更を加えるときのルールをまとめる。
対象は **ブランチ戦略**・**コミットメッセージ**・**Pull Request (PR)**・**レビュー手順** の4つ。

## 目次

- [全体の流れ](#全体の流れ)
- [ブランチ戦略](#ブランチ戦略)
  - [ブランチの種類](#ブランチの種類)
  - [ブランチ名の付け方](#ブランチ名の付け方)
  - [main ブランチのルール](#main-ブランチのルール)
- [コミットメッセージ](#コミットメッセージ)
- [Pull Request](#pull-request)
  - [PR を出す前のチェック](#pr-を出す前のチェック)
  - [PR の作成](#pr-の作成)
  - [PR テンプレート](#pr-テンプレート)
- [レビュー手順](#レビュー手順)
  - [レビュアーの決め方](#レビュアーの決め方)
  - [レビュアーが確認すること](#レビュアーが確認すること)
  - [コメントの書き方](#コメントの書き方)
  - [指摘への対応(作成者)](#指摘への対応作成者)
  - [マージ](#マージ)
- [リポジトリ設定(管理者向け)](#リポジトリ設定管理者向け)

## 全体の流れ

```
main から作業ブランチを作成
  → PR Draft作成
  → 実装・テスト追加
  → ローカルでビルド・テスト
  → push して PR を作成 (CI が自動実行)
  → レビュー・修正
  → CI 成功 + Approve でマージ
  → 作業ブランチを削除
```

```bash
git switch main
git pull origin main
git checkout -b feature/low-pass-filter

# ... 実装・コミット ...

git push -u origin feature/low-pass-filter
# GitHub 上で main 向けの PR Draft を作成する
```

## ブランチ戦略

**GitHub Flow** を採用する。長期間存在するブランチは `main` のみで、すべての変更は `main` から切った短命な作業ブランチで行い、PR 経由で `main` にマージする。

### ブランチの種類

ブランチ | 用途 | 派生元 | マージ先
--- | --- | --- | ---
`main` | 常にビルド・テスト・動作することを保つ | — | —
`feature/*` | 機能・サンプルの追加 | `main` | `main`
`fix/*` | バグ修正・失敗しているテストの修正 | `main` | `main`
`docs/*` | ドキュメントのみの変更 | `main` | `main`
`test/*` | テストのみの追加・修正 | `main` | `main`
`refactor/*` | 振る舞いを変えないコード整理 | `main` | `main`

### ブランチ名の付け方

- 形式: `<種類>/<内容>`
- `<内容>` は **英小文字のケバブケース**(単語をハイフンでつなぐ)で、何をするブランチか分かる名前にする
- Issue がある場合は番号を入れてもよい(例: `fix/12-moving-average-overflow`)

```
良い例: feature/low-pass-filter, fix/clamp-upper-bound, docs/contributing-guide
悪い例: feature/test, Feature/LowPassFilter
```

### main ブランチのルール

- `main` へ **直接 push しない**。必ず PR を経由する
- CI(`ROS 2 CI`)が失敗している PR はマージしない
- 作業ブランチは小さく・短命に保つ(目安: 数日以内にマージ)。長引く場合はこまめに `main` を取り込む

```bash
# 作業ブランチに main の最新を取り込む
git fetch origin
git merge origin/main
```

## コミットメッセージ

形式は `<種類>: <変更内容の要約>`。要約は日本語でよい。

種類 | 用途 | 例
--- | --- | ---
`add` | ファイル・機能・サンプルの追加 | `add: LowPassFilter クラスを追加`
`fix` | バグ修正 | `fix: clamp で上限値が含まれない不具合を修正`
`update` | 既存機能の変更・改善 | `update: MovingAverage の窓幅を可変にする`
`refactor` | 振る舞いを変えないリファクタリング | `refactor: 移動平均の計算処理を関数に分離`
`test` | テストの追加・修正 | `test: BatteryMonitor の境界値テストを追加`
`docs` | ドキュメント・コメントの変更 | `docs: 各テストに確認内容のコメントを追加`
`ci` | CI/CD 設定の変更 | `ci: Humble をビルドマトリクスに追加`
`chore` | 上記以外の雑務(.gitignore など) | `chore: build/ を .gitignore に追加`

- 1コミット1目的にする(機能追加とリファクタリングを混ぜない)
- 要約で書ききれない場合は、1行空けて本文に「なぜ変更したか」を書く

## Pull Request

### PR を出す前のチェック

CI と同じ手順をローカルで実行し、すべて通ることを確認する。

```bash
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
colcon test
colcon test-result --all --verbose
```

- ロジックを追加・変更したら **単体テストも追加・更新する**。
- 不要なファイル(`build/` `install/` `log/` など)をコミットしていないか確認する

### PR の作成

- マージ先(base)は `main`
- タイトルはコミットメッセージと同じ形式(`<種類>: <要約>`)にする
- 説明は [PR テンプレート](#pr-テンプレート) に沿って書く
- 1つの PR では1つの目的だけを扱う。差分が大きくなる場合(目安: 400行超)は分割を検討する

### PR テンプレート

PR 作成時には [.github/pull_request_template.md](.github/pull_request_template.md) の内容が説明欄に自動で入る。各項目を埋め、該当しない項目は「なし」と書く。

```markdown
## 概要
<!-- この PR で何を変更したかを 1〜3 行で -->

## 変更の背景・目的
<!-- なぜこの変更が必要か。関連 Issue があれば "Closes #番号" と書く -->

## 変更内容
-

## 動作確認
<!-- 実行したコマンドと結果。ノードを動かした場合はその手順も -->
- [ ] `colcon build` が成功する
- [ ] `colcon test` / `colcon test-result --all --verbose` で失敗がない

## チェックリスト
- [ ] ロジックの追加・変更に対応する単体テストを追加・更新した
- [ ] ブランチ名・コミットメッセージが CONTRIBUTING.md の規約に沿っている
- [ ] 必要に応じて README / docs を更新した
- [ ] 不要なファイル (build/, install/, log/ など) を含めていない

## レビューで特に見てほしい点
<!-- 自信のない箇所、設計の判断に迷った箇所など -->
```

## レビュー手順

### レビュアーの決め方

- PR 作成時に GitHub の **Reviewers** で最低1人を指定する
- マージには **1人以上の Approve** が必要

### レビュアーが確認すること

まず CI の結果を確認し、失敗していれば作成者に修正を依頼してからレビューする。

観点 | 確認内容
--- | ---
目的 | PR の概要と差分が一致しているか。目的外の変更が混ざっていないか
正しさ | 仕様どおりに動くか。境界値・異常値(0、負数、空、NaN など)の扱いは適切か
テスト | 変更に対応するテストがあるか。テスト名と内容から期待動作が読み取れるか。正常系だけでなく異常系もあるか
設計 | ロジックが ROS ノードから分離され、ノードを起動せずにテストできる構成になっているか
可読性 | 命名・コメントが分かりやすいか。既存コードのスタイルと揃っているか
依存関係 | 新しい依存を追加した場合、`package.xml` / `CMakeLists.txt` / `setup.py` に正しく記載されているか
ドキュメント | 使い方や構成が変わった場合、README や docs が更新されているか

### コメントの書き方

- 指摘は「何が問題か」と「どうすればよいか(案)」をセットで書く
- 人ではなくコードに対してコメントする

コード行へのコメントは、`Files changed`からコメントする行を選択して、`Start a review` で書くと **Pending**(自分にしか見えない下書き)になる。**Review changes → Submit review** でレビューを送信するまで、作成者には届かず通知もされない。書き終えたら必ず送信すること。

レビュー完了時は GitHub の「Review changes」から次のいずれかを選ぶ。

- **Approve** — 指摘がなく、マージしてよい
- **Request changes** — 指摘がある
- **Comment** — 質問のみ、または判断を保留する

### 指摘への対応(作成者)

1. 指摘ごとに修正し、追加コミットとして push する(レビュー中は force push しない。差分が追いにくくなるため)
1. 各コメントに対応内容を返信する(例: 「abc1234 で修正しました」)。修正しない場合は理由を書く
1. スレッドは **指摘したレビュアーが** 解決済み(Resolve conversation)にする
1. すべて対応したら、レビュアーに再レビューを依頼する

#### スレッドの解決(Resolve conversation)

- 対象は **Files changed タブでコード行に付けたレビューコメント** のみ。Conversation タブに直接書いた通常コメントには Resolve ボタンがない
- スレッド下部の **Resolve conversation** を押すと解決済みになり、スレッドが折りたたまれる
- 修正が不十分だった場合、レビュアーは **Unresolve conversation** で未解決に戻し、あらためて指摘する
- GitHub のステータスは「解決済み / 未解決」の2種類のみ(Azure DevOps の Won't fix 等はない)。修正しない場合は、理由を返信してレビュアーの判断で Resolve する
- 未解決のスレッドが残っていると、リポジトリ設定により **マージできない**

### マージ

次の条件をすべて満たしたら、**PR の作成者が** マージする。

- [ ] CI(`ROS 2 CI`)が成功している
- [ ] 1人以上の Approve がある
- [ ] 未解決のレビューコメントがない
- [ ] `main` とコンフリクトしていない

マージ方法は **Create a merge commit** を使う。マージ後は作業ブランチを削除する。

```bash
# マージ後のローカル後片付け
git switch main
git pull origin main
git branch -d feature/low-pass-filter
```

## リポジトリ設定(管理者向け)

上記ルールを GitHub 側で強制するため、**Settings → Branches → Add branch ruleset**(または Branch protection rule)で `main` に次を設定する。

- Require a pull request before merging
  - Required approvals: `1`
  - Dismiss stale pull request approvals when new commits are pushed
  - Require conversation resolution before merging
- Require status checks to pass
  - 必須チェックに `build-and-test` を指定
  - Require branches to be up to date before merging
- Block force pushes

また **Settings → General → Pull Requests** で次を設定する。

- Allow merge commits のみ有効にする
- Automatically delete head branches を有効にする