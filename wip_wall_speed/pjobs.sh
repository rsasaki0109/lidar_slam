# pjobs.sh dataset from to stride < "name ENV=.. -- json"
cd /tmp/claude-0/s/949470070452/scratchpad/real; export A="$1 $2 $3 $4"
xargs -P ${P:-4} -d '\n' -I{} bash -c 'l=$1; n=${l%% *}; r=${l#* }; e=${r%%-- *}; j=${r#*-- }; set -- $A; env $e timeout 500 port0/lio $1 x_$n.tum "$j" $2 $3 $4 > x_$n.log 2>&1' _ {}
