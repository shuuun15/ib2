# terminator の各ペインで動くシェルの設定（start.sh が bash --rcfile で読み込む）。
# 起動コマンドを履歴に入れてから実行するので、Ctrl+C などで止まったあとは「↑ → Enter」で再起動できる。
# 環境変数: PANE_ROLE（gse|sim|score|work|log）, TEAM, TRIAL, STAGE
[ -f ~/.bashrc ] && . ~/.bashrc

printf -v PANE_CMD '%q %q' "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/pane.sh" "$PANE_ROLE"
# 採点は、↑ で呼び出してから STAGE などを書き換えられるように、設定もコマンドに含める
[ "$PANE_ROLE" = score ] && printf -v PANE_CMD 'TEAM=%q TRIAL=%q STAGE=%q %s' "${TEAM:-test}" "${TRIAL:-1}" "${STAGE:-1}" "$PANE_CMD"
unset PANE_ROLE TEAM TRIAL STAGE

# 履歴ファイルはこの設定のあとに読み込まれる。↑ の1回目に起動コマンドを出すため、最初のプロンプトの直前に履歴へ入れる
PANE_PROMPT_COMMAND=("${PROMPT_COMMAND[@]}")
PROMPT_COMMAND=pane_first_run
pane_first_run() {
  local cmd="$PANE_CMD"
  PROMPT_COMMAND=("${PANE_PROMPT_COMMAND[@]}")
  unset PANE_CMD PANE_PROMPT_COMMAND
  unset -f pane_first_run
  history -s -- "$cmd"
  echo "\$ $cmd"
  eval "$cmd"
}
