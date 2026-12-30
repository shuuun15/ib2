# 配置を作って飛ばすスキル

RoboCup@Space 2026 の本番の配置は公開されません。このスキル `rcjp-space-fly` を使うと、公式の部品で作った新しい配置でシミュレータを飛ばし、結果を確かめる作業を Claude Code に任せられます。手順は [SKILL.md](SKILL.md) にあります。

配置の作成、起動、飛行、停止には [`launch/`](../launch/README.md) の `ib2` コマンドを使います。**このフォルダだけでは飛行できません。**

## ファイル

| ファイル | 役割 |
|---|---|
| `SKILL.md` | Claude Code が読む手順書（空きの確認、配置の作成、飛行、結果の確認、後片付け） |
| `scripts/dump_frames.py` | 飛行の記録 `rec.bag` から画像を取り出す（競技用のイメージの中で動かす） |

## 入れ方

先に [`launch/SETUP.md`](../launch/SETUP.md) の2〜4章で環境を用意し、`./ib2 check` で `すべてそろっている` と出ることを確かめます。

次に、このリポジトリの最上位で実行します。

```bash
mkdir -p ~/.claude/skills && cp -r rcjp-space-fly ~/.claude/skills/
```

Claude Code で `/rcjp-space-fly` と入力すると使えます。`SKILL.md` は、このリポジトリが `~/ib2-launch` にあるものとして書いています。別の場所に置いたときは、`SKILL.md` の `L=` の行を書き換えます。
