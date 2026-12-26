#!/bin/sh
[ -f deck.cir ] || exit 1
cat "${0%/*}/samples.txt" > out.txt
