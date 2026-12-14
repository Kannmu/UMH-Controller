# UMH v7 FPGA

`UMH_7.ldf` targets `LCMXO2-2000HC-4MG132C`. The source clock is the 8 MHz STM32 PA8 HSE MCO; the checked-in `EHXPLLJ` generates a 64 MHz FPGA clock (512 MHz VCO / CLKOP_DIV=8). Keep `UMH_7.lpf` as the source constraint file. Files generated under `UMH_7_1/` are build outputs and may be deleted and regenerated.

Normal SPI1 control uses mode 0 at 42.5 MHz. The 16-byte status snapshot is taken at chip select, with the status MISO stream registered on falling SCK edges. The synchronized PLL LOCK appears as status bit 13 for diagnostics. Output enable stays under `running` and `stop_event`.

`MOD_FIXED` (`0x17`) enables common-level mode for the phases and channel-enable markers loaded through the frame path. Bit 1 selects one FIFO pop per carrier period at 40 kHz when set and one every two periods at 20 kHz when clear. `MOD_FEED` (`0x1A`) bypasses the regular frame parser: the opcode and version precede up to 255 envelope bytes for the 1024×8 level FIFO, and CS deassertion ends the transaction. In the status snapshot, byte 1 holds the low eight fill bits and byte 14 bits `[1:0]` hold the upper two. The MCU also accepts the earlier byte 14 bits `[7:6]` layout.

The FPGA provides a raw PDM stream over `SPI_MIC_*`, gated I/Q for calibration and an independent `MIC_AUDIO_READ` PCM diagnostic path.

The four parallel WS2812C-2020-V6 devices share one DI line and receive a single 24-bit GRB word in 30 µs. The serializer counts reset-low time during idle, so a pending update can start as soon as the 20,000-cycle reset interval (312.5 µs at 64 MHz) has elapsed. The device minimum is 280 µs. A color received during transmission takes the next available slot. An isolated update schedules two sends.

## Reproducible Diamond build on Windows

Use the wrapper from the FPGA directory. It sets the Diamond environment, feeds `build_full.tcl` to Diamond's Tcl shell, captures the complete transcript in `UMH_7_1/pnmainc.log`, runs Synthesis, Map, PAR, Bitgen and Jedecgen, and checks that all required outputs exist.

```powershell
Set-Location 'D:\Data\OneDrive\Projects\UMH\Software\UMH Controller\FPGA'
cmd /d /c run_diamond.cmd
```

Run only one Diamond build at a time. A successful wrapper exit requires the completion marker `UMH_7_1 Diamond build completed`, `PAR_SUMMARY::Run status = Completed`, `PAR_SUMMARY::Number of errors = 0`, and fresh `.ncd`, `.par`, `.twr`, `.bit`, and `.jed` files in `UMH_7_1/`. The files normally used for programming are `UMH_7_1\UMH_7_UMH_7_1.bit` and `UMH_7_1\UMH_7_UMH_7_1.jed`.

If a previous interrupted run left a locked `.ngd` or `.ncd`, close Diamond and any `pnmainc`, synthesis, map, PAR or trace process, then retry with:

```powershell
$env:CLEAN_DIAMOND = '1'
cmd /d /c run_diamond.cmd
Remove-Item Env:CLEAN_DIAMOND
```

The clean option removes stale generated implementation files before starting; it never removes source RTL, the project file, or constraints. If the wrapper still fails, inspect the last error in `UMH_7_1/pnmainc.log` and compare it with `UMH_7_1/UMH_7_UMH_7_1.mrp` and the trace report before changing RTL.

Do not invoke `synthesis.exe` directly and do not use `pnmainc -batch`. Diamond's Tcl shell must be launched through `run_diamond.cmd`, otherwise its message-data and installation paths are incomplete. For the MachXO2 PLL keep `FEEDBK_PATH("INT_DIVA")` and the phase-aligned `CLKOP_CPHASE`; `INT_OP` is rejected by Map.
