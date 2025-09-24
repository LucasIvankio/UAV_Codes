# Retrieves the Raspberry Pi Serial # from /proc/cpuinfo,
# then converts to decimal and returns the four lowest decimal digits
SERNO=`cat /proc/cpuinfo | grep Serial | awk -F': ' '{print $2}'`
DEC_SERNO=`printf "%d" $((16#$SERNO))`
LOWFOURDIGITS=$(($DEC_SERNO % 10000))
echo $LOWFOURDIGITS
