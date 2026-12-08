# Quartus (Linux) + GHDL
PROJECT = PowerMeasurmentCyclone
TESTS   = tb_ADC_Chain tb_Linea tb_Measurement_Scaler tb_Power_Supervisor tb_UART_Link tb_LCD_Display
GHDL    = ghdl
GFLAGS  = --std=08 -frelaxed --workdir=sim_build

all: compile

# Sintesis, fitter, ensamblador y tiempos -> output_files/$(PROJECT).sof
compile:
	quartus_map --read_settings_files=on --write_settings_files=off $(PROJECT) -c $(PROJECT)
	quartus_fit --read_settings_files=off --write_settings_files=off $(PROJECT) -c $(PROJECT)
	quartus_asm --read_settings_files=off --write_settings_files=off $(PROJECT) -c $(PROJECT)
	quartus_sta $(PROJECT) -c $(PROJECT)

# Solo analisis y sintesis
syn:
	quartus_map --read_settings_files=on --write_settings_files=off $(PROJECT) -c $(PROJECT)

# Programa la FPGA por JTAG (USB-Blaster)
flash:
	quartus_pgm -c "USB-Blaster" -m jtag -o "p;output_files/$(PROJECT).sof"

# Corre todos los testbenches con GHDL
test:
	@mkdir -p sim_build
	@$(GHDL) -a $(GFLAGS) src/*.vhd tb/*.vhd
	@for t in $(TESTS); do \
		$(GHDL) -e $(GFLAGS) $$t && \
		$(GHDL) -r $(GFLAGS) $$t --stop-time=200ms 2>&1 | grep -E "TEST OK|TODO OK|errores|FALLA|error" ; \
	done

clean:
	rm -rf db incremental_db output_files sim_build *.qws *.summary *.rpt *.smsg *.done *.jdi *.pin *.chm

.PHONY: all compile syn flash test clean
