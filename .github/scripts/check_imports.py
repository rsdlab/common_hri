#!/usr/bin/env python3
"""CI 用: ビルド後の環境で Python スクリプトの import と名前の参照を検証する。

使い方: python3 check_imports.py <script.py> [<script.py> ...]
(事前に install/setup.bash を source しておくこと)

チェック内容:
  1. 各スクリプトを実際に import する
     - 存在しない msg / srv / action 名の import
     - package.xml に書き漏れた依存モジュール
     などがあればここで失敗する。
     (__name__ が "__main__" にならないので、ノード本体は起動しない)
  2. pyflakes で静的解析する
     - `from xxx import *` 経由で使っている名前が実際に存在するか
     - 定義されていない名前を使っていないか(タイプミスなど)
       ※ ループの後半で代入される変数なども検出してしまうため、こちらは警告のみ(CI は失敗しない)
"""
import ast
import importlib.util
import sys
import traceback

from pyflakes import checker, messages


def check(path):
    errors = []
    warnings = []

    # 1. 実際に import してみる
    spec = importlib.util.spec_from_file_location("ci_import_check", path)
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except Exception:
        return [f"import に失敗しました:\n{traceback.format_exc()}"], []

    # 2. pyflakes で未定義の名前を探す
    with open(path, encoding="utf-8") as f:
        tree = ast.parse(f.read(), filename=path)
    for msg in checker.Checker(tree, filename=path).messages:
        if isinstance(msg, messages.ImportStarUsage):
            # import * 経由の名前: import 済みモジュールに実在するか確認する
            name, source = msg.message_args
            if not hasattr(module, name):
                errors.append(f"{msg.lineno}行目: '{name}' は {source} に存在しません")
        elif isinstance(msg, messages.UndefinedName):
            warnings.append(f"{msg.lineno}行目: '{msg.message_args[0]}' が定義されていない可能性があります")
    return errors, warnings


def main():
    failed = False
    for path in sys.argv[1:]:
        errors, warnings = check(path)
        # GitHub Actions のログ上でエラー / 警告として表示される形式
        for w in warnings:
            print(f"::warning file={path}::{w}")
        for e in errors:
            print(f"::error file={path}::{e}")
        if errors:
            failed = True
        else:
            print(f"OK: {path}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
