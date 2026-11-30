# env: VCD (empty = vectorless), PDK_REF (ihp-sg13cmos5l/libs.ref of the Ciel PDK)
set F [file dirname [file normalize [info script]]]/../../src/runs/margin5/final
set L $::env(PDK_REF)
read_liberty $L/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
read_liberty $L/sg13cmos5l_sram/lib/RM_IHPSG13_1P_256x32_c2_bm_bist_typ_1p20V_25C.lib
read_verilog $F/nl/tt_um_akln0401_nuntius.nl.v
link_design tt_um_akln0401_nuntius
read_sdc $F/sdc/tt_um_akln0401_nuntius.sdc
read_spef $F/spef/nom/tt_um_akln0401_nuntius.nom.spef
if {$::env(VCD) ne ""} {
  read_vcd -scope tb/user_project $::env(VCD)
}
report_activity_annotation
report_power
