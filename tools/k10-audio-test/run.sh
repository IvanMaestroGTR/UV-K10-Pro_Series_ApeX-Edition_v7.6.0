#!/bin/sh
cd "$(dirname "$0")"; cc -std=gnu11 -O1 -g -Wall -Wno-unused-function -Wno-pointer-to-int-cast -Wno-deprecated-declarations -fsanitize=address,undefined -DENABLE_K10 -Istub -I../../App test.c -lm -o /tmp/k10_audio_test && /tmp/k10_audio_test
