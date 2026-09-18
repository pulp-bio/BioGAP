# Vendored NCS/Zephyr patches

**Current status 2026-09-17: NEITHER patch below is currently applied.** Both
were reverted (`git checkout -- <file>` from inside the zephyr checkout) to
get a clean, stock-Zephyr baseline before re-running the SD fill-test
throughput sweep -- see the `project-ble-sd-pipeline` memory for why (the
directly-measured 200-999ms card-busy stretches point at real SD-card-internal
behavior, not a driver bug, so a stock baseline was needed to stop attributing
throughput/reliability results to patches that may not be the actual factor).
Re-apply with `git apply` per the instructions below if/when needed again.

Local modifications to the vendored NCS/Zephyr checkout at `C:\ncs\v2.6.1\zephyr`,
which lives outside this repo and is not touched by `git` here. `west update`
does not know these patches exist and will not reapply them, so re-apply
manually after any `west update` that touches `zephyr/subsys/sd/` (or, longer
term, wire this into a post-update script).

## Applying a patch

From inside the zephyr checkout (it's its own git repo):

```
cd /c/ncs/v2.6.1/zephyr
git apply /c/Users/giusy/BIOGAP/BioGAP/Firmware/patches/<name>.patch
```

Reverting: `git checkout -- <file>` from inside that same checkout.

## Patches

- **`zephyr-sd_ops-acmd23-pre-erase-hint.patch`** -- applies against zephyr
  commit `3758bcbf` (NCS v2.6.1's pinned revision). Sends `CMD55`+`ACMD23`
  (`SET_WR_BLK_ERASE_CNT`) before `CMD25` in `subsys/sd/sd_ops.c`'s
  `card_write()`, hinting the SD card how many blocks are about to be
  written so it can pre-erase that span up front instead of reactively
  mid-transfer. Added while investigating a `fs_write() -> -EIO` failure that
  died partway through a 14-block write (8 of 14 blocks written) under
  sustained WULPUS/2.5ms streaming -- see the `project-ble-sd-pipeline`
  memory for full context. Advisory only: if the card ignores ACMD23, the
  write proceeds exactly as before. **First hardware trial (fresh/power-cycled
  card): failed sooner (12 of 14 blocks) than the pre-ACMD23 baseline (20 good
  writes first) -- inconclusive on one trial, but concerning enough that it
  might be making things worse on this card's controller. Needs the
  diagnostics patch below to actually confirm, and more repeated trials.**

- **`zephyr-sdhc_spi-write-response-skip-fix.patch`** -- applies against the
  same pinned revision. Two things in `drivers/sdhc/sdhc_spi.c`'s
  `sdhc_spi_write_data()`:
  1. **Real fix, meant to be permanent**: the data-response-token read after
     each block used a bare single-byte `sdhc_spi_rx()`, with zero tolerance
     for the card inserting idle (`0xFF`) bytes before actually driving its
     response -- unlike the read path just above it in the same file, which
     already correctly uses `sdhc_skip(dev, 0xff)` for exactly this reason.
     **Confirmed as a real, live bug on hardware 2026-09-17**: diagnostic
     logging caught `"SD DATA RESPONSE: unknown token 0xff at block 2/15"` --
     i.e. the driver read a premature idle byte and mis-reported it as a
     card-side failure. Fixed by using `sdhc_skip()` here too. This may
     explain some/all of the `fs_write() -> -EIO` failures chased under
     "Open issue -- SD card write reliability" -- **not the SLC-write-cache
     exhaustion theory from that section, a plain driver timing bug instead**
     -- and plausibly explains why it correlated specifically with WULPUS
     streaming (tighter concurrent SPI/GPIO handshake timing with the MSP430
     means more scheduling jitter on the SD write thread, more chances to
     hit this race) and not EXG. Re-test needed to see how much of the
     failure rate this alone accounts for.
  2. Temporary `LOG_ERR` instrumentation at every failure exit point in the
     same function (`spi_write()`, `sdhc_spi_wait_unbusy()`, the `STOP_TRAN`
     tail, CRC/WRITE/unknown response tokens), tagged with the 1-based block
     number, so any further `-EIO` can still be traced to its exact origin.
     This part is temporary -- revert once confident the response-token fix
     above has resolved (or not) the failures, since it's diagnostic noise
     otherwise.
  3. **A second real bug, found when (1) alone didn't fully fix it**: the
     helper backing `sdhc_skip()`/`sdhc_skip_n()` used
     `do { ... } while (buf == skip_val && retries--);` -- when `retries`
     (`uint32_t`) is already 0 and `buf` still equals `skip_val`, the `&&`
     short-circuits the loop exit correctly, but `retries--` still executes
     as a side effect, underflowing 0 to `UINT32_MAX`. The post-loop
     `retries == 0` check then never fires, so the function falls through
     to `return buf` -- silently returning `skip_val` itself (`0xFF`) as if
     it were a real byte, instead of the intended `-ETIMEDOUT`. Inherited
     from upstream Zephyr's original `sdhc_skip()`; harmless there with its
     `SD_SPI_SKIP_RETRIES=1000000` budget (essentially unreachable), but
     confirmed on hardware 2026-09-17 to actually fire with this file's much
     smaller `SD_SPI_WRITE_RESPONSE_RETRIES` -- a card response merely
     slower than the retry budget mis-reported as `"unknown token 0xff"`
     instead of a clean timeout, identical-looking to the bug (1) fixed but
     for a different reason. Rewritten to check-then-decrement instead of
     decrement-in-the-loop-condition. Also raised
     `SD_SPI_WRITE_RESPONSE_RETRIES` from 64 to 1000: since the loop was
     broken, 64 was never actually a validated bound, just a guess -- 1000
     keeps the "fail fast, don't hang for seconds" property (still ~1000x
     smaller than `SD_SPI_SKIP_RETRIES`) while giving real margin.
     **Also found, still unexplained**: a separate occurrence in the same
     test run logged `"SD DATA RESPONSE: unknown token 0xe0 at block 2/4"`
     -- `0xE0`'s LSB is 0, so it doesn't even have valid data-response-token
     framing (bit0 must be 1 per spec). Not accounted for by either bug
     above (both of those only ever surface `0xFF`, never an arbitrary
     other byte). Genuinely open -- could be a real transmission glitch, a
     byte-alignment issue, or something else. Needs its own investigation
     if it keeps recurring after this patch.
