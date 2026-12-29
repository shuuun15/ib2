# 配置を作って飛ばすスキル

RoboCup@Space 2026 の本番の配置は公開されません。このスキル `rcjp-space-fly` を使うと、公式の部品で作った新しい配置でシミュレータを飛ばし、結果を確かめる作業を Claude Code に任せられます。手順は [SKILL.md](SKILL.md) にあります。

手元の環境で使っているものをそのまま置いています。**このフォルダだけでは飛行できません。**「含まれていないもの」も用意する必要があります。

## ファイル

| ファイル | 役割 |
|---|---|
| `SKILL.md` | Claude Code が読む手順書（空きの確認、配置の生成と検証、飛行、結果の確認、後片付け） |
| `scripts/new_stage.py` | 公式の部品で配置を作り、壁への食い込みや撮影できる位置があるかを確かめる |
| `scripts/result.py` | 1回の飛行の記録から、得点、接触、撮影の成否などを表示する |
| `scripts/dump_frames.py` | 飛行の記録 `rec.bag` から画像を取り出す（競技用のイメージの中で動かす） |

## 入れ方

このリポジトリの最上位で実行します。

```bash
mkdir -p ~/.claude/skills && cp -r rcjp-space-fly ~/.claude/skills/
```

Claude Code で `/rcjp-space-fly` と入力すると使えます。

## 用意するもの

`new_stage.py` は次のものを読みます。場所が違うときは環境変数で指定します。

| もの | 環境変数 | 指定しないとき |
|---|---|---|
| 競技環境のリポジトリ [rcjp_space_2026](https://github.com/RoboCupAtSpaceJP/rcjp_space_2026) | `RCJP_REPO` | `~/erasers_ws/ib2/int-ball2_simulator/rcjp_space_2026` |
| 競技プログラムのコード（[`ercup2026` ブランチ](https://github.com/shuuun15/ib2/tree/ercup2026)の `src/rcjp_mission/src`） | `RCJP_CODE` | `~/erasers_ws/ib2/src/rcjp_mission/src` |
| 船内モデル（指定したフォルダの `data/jpm.dae`） | `RCJP_WORK` | `~/claude_ws/ib2/2026-12-24_obstacle-avoidance-design` |

船内モデルは JAXA のモデルなので置いていません。競技環境のイメージから取り出せます。

```bash
mkdir -p ~/claude_ws/ib2/2026-12-24_obstacle-avoidance-design/data && docker run --rm --entrypoint cat ib2_simulator_rcjp2026:latest /home/nvidia/IB2/Int-Ball2_platform_simulator/src/platform_sim/description/media/meshes/iss/jpm.dae > ~/claude_ws/ib2/2026-12-24_obstacle-avoidance-design/data/jpm.dae
```

Python には `numpy`、`scipy`、`trimesh`、`pycollada`、`pyyaml` が必要です。`SKILL.md` のコマンドは `~/claude_ws/ib2/2026-12-24_photo-task/.venv` の Python を使うので、自分の環境に合わせて書き換えます。

## 含まれていないもの

- 起動と飛行の道具（`six.sh`、`run_mission.sh` など）。`SKILL.md` の `$W/launch/` は手元の作業フォルダを指し、このリポジトリの [`launch/`](../launch/README.md) とは別です。
- 競技用のイメージ `ib2_team:01`。作り方は `ercup2026` ブランチの `docs/SETUP.md` にありますが、画像認識モデルは公開していません。

`SKILL.md` にある「利用者の指示」は手元で使うときの決まりです。
