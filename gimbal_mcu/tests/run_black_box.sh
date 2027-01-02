#!/bin/sh
# The black box test, then broken versions that it must reject.
set -e
out=build/gimbal_mcu/black_box
mkdir -p $out
build() { ${CXX:-c++} -std=gnu++17 -g -fsanitize=address,undefined -Wall -Wextra -Werror -Iinclude "$@" -o $out/test; }
build gimbal_mcu/tests/test_black_box.cpp gimbal_mcu/drivers/black_box.cpp
$out/test
mutant() {
    rm -rf $out/src; mkdir -p $out/src/tests $out/src/drivers
    cp gimbal_mcu/tests/test_black_box.cpp $out/src/tests; cp gimbal_mcu/drivers/black_box.* $out/src/drivers
    sed -i "$2" $out/src/drivers/black_box.cpp
    ! cmp -s $out/src/drivers/black_box.cpp gimbal_mcu/drivers/black_box.cpp || { echo "$1: no change"; exit 1; }
    build $out/src/tests/test_black_box.cpp $out/src/drivers/black_box.cpp
    if $out/test > /dev/null 2>&1; then echo "$1: not noticed"; exit 1; fi
    echo "broken on purpose, noticed: $1"
}
mutant "damage accepted" 's/&& out.check == slot_check(out);/;/'
mutant "damaged event accepted" 's/&& out.check == apcam_gmcu_event_check(out);/;/'
mutant "old run forgotten" 's/const bool kept = warm/const bool kept = false \&\& warm/'
mutant "cold RAM trusted" 's/memory.magic == MAGIC && memory.magic_check == ~MAGIC/true/'
mutant "never stands still" 's/frozen_ = !no_freeze_;/frozen_ = false;/'
mutant "stands still during USB" 's/frozen_ = !no_freeze_;/frozen_ = true;/'
mutant "lost events hidden" 's/<= EVENTS)/<= 60000)/'
