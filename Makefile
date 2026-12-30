# SPDX-License-Identifier: AGPL-3.0-or-later
CC      ?= cc
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Werror -Iinclude
NC_CF   := -std=c11 -O2 -Wall -Wextra -Werror -Wconversion -Iinclude
ASAN_CF := -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude
SRC_BASE := src/novsa_dsp.c src/novsa_sync.c src/nodss_nr_vsa.c
SRC_NC   := src/noclock_lte.c src/noclock_metro.c
SRC      := $(SRC_BASE) $(SRC_NC)
CLI      := tools/noclock_verify.c
OBJS_BASE := $(SRC_BASE:.c=.o)
OBJS_NC   := $(SRC_NC:.c=.o)
OBJS      := $(OBJS_BASE) $(OBJS_NC)

.PHONY: all clean check

all: noclock_verify noclock_verify_asan

$(OBJS_BASE): %.o: %.c include/nodss.h include/novsa.h
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJS_NC): %.o: %.c include/noclock.h include/nodss.h include/novsa.h
	$(CC) $(NC_CF) -c -o $@ $<

noclock_verify: $(OBJS) $(CLI)
	$(CC) $(NC_CF) -o $@ $(CLI) $(OBJS) -lm

noclock_verify_asan: $(SRC) $(CLI)
	$(CC) $(ASAN_CF) -o $@ $(CLI) $(SRC) -lm

noclock_unit: tests/noclock_unit.c src/noclock_metro.c include/noclock.h
	$(CC) $(NC_CF) -o $@ tests/noclock_unit.c src/noclock_metro.c -lm

noclock_unit_asan: tests/noclock_unit.c src/noclock_metro.c include/noclock.h
	$(CC) $(ASAN_CF) -o $@ tests/noclock_unit.c src/noclock_metro.c -lm

check: all noclock_unit noclock_unit_asan
	@python3 -c 'import re, sys; files=["src/noclock_lte.c","src/noclock_metro.c","tools/noclock_verify.c"]; bad=0; wh=0; al=0; \
	[ (lambda txt,f: None)(open(f).read(), f) for f in files ]; \
	print("P10 check:"); \
	for_out=[]; \
	exec("""\nfor f in files:\n s=open(f).read()\n wh += len(re.findall(r"\\bwhile\\s*\\(", s))\n if f.startswith("src/"): al += len(re.findall(r"\\b(malloc|calloc|realloc|free)\\s*\\(", s))\n depth=0; start=0; cur=""\n for i,ln in enumerate(s.splitlines(),1):\n  if depth==0 and re.match(r"^(?:static\\s+)?[A-Za-z_][\\w\\s\\*]*\\b([A-Za-z_]\\w*)\\s*\\(", ln) and not ln.strip().endswith(";"): cur=ln.strip(); start=i\n  depth += ln.count("{") - ln.count("}")\n  if depth==0 and cur and "}" in ln:\n   ln_cnt = i - start + 1\n   if ln_cnt > 60: print("  LONG", f, start, ln_cnt, cur); bad+=1\n   cur=""\n"""); \
	print(f"P10_FN_LEN_CHECK bad={bad} while={wh} alloc={al}"); sys.exit(1 if (bad or wh or al) else 0)'
	@nm $(OBJS) | awk '$$2 ~ /^[bBdD]$$/ { print; n++ } END { print "STATIC_DATA_BSS_COUNT", n+0; exit (n>0) }'
	python3 tests/independent_clock_ref.py --bin ./noclock_verify
	python3 tests/independent_clock_ref.py --bin ./noclock_verify_asan

	./noclock_unit
	./noclock_unit_asan

clean:
	rm -f $(OBJS) noclock_verify noclock_verify_asan noclock_unit noclock_unit_asan

.PHONY: tx_test
tx_test:
	$(CC) -std=c11 -O1 -g -Wall -Wextra -Werror -Wpedantic -Wconversion -Wshadow -fsanitize=address,undefined -Iinclude src/softsim_gate.c src/noclock_twoway.c tests/test_tx_variant.c -lm -o /tmp/NoClock_tx_test
	/tmp/NoClock_tx_test
	rm -f /tmp/NoClock_tx_test
