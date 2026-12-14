set project_file [file normalize [file join [pwd] UMH_8.ldf]]
if {[catch {prj_project open $project_file} err]} {
    puts "ERROR: project open failed: $err"
    exit 1
}
foreach step {Synthesis Map PAR} {
    if {[catch {prj_run $step -impl impl} err]} {
        puts "ERROR: $step failed: $err"
        catch {prj_project close}
        exit 1
    }
}
# PAR may return success even when a frequency preference failed.
proc report {extension} {
    set f [open [file join impl UMH_8_impl.$extension] r]
    set data [read $f]
    close $f
    return $data
}
set timing [report twr]
set usage [report mrp]
set pads [report pad]
if {![regexp {Timing errors: 0 \(setup\), 0 \(hold\)} $timing] ||
    ![regexp {64\.000 MHz\|} $timing] || ![regexp {42\.500 MHz\|} $timing] ||
    ![regexp {Number of block RAMs: +8 out of 8} $usage]} {
    puts "ERROR: timing or EBR budget"
    exit 1
}
foreach pad {spi_mic_cs_n spi_mic_sck spi_mic_miso} {
    if {[string first $pad $pads] < 0} { puts "ERROR: missing $pad" ; exit 1 }
}
if {[catch {prj_run Export -impl impl -task Bitgen} err]} {
    puts "ERROR: Bitgen failed: $err"
    catch {prj_project close}
    exit 1
}
if {[catch {prj_run Export -impl impl -task Jedecgen} err]} {
    puts "ERROR: Jedecgen failed: $err"
    catch {prj_project close}
    exit 1
}
prj_project close
puts "impl Diamond build completed"
exit 0
