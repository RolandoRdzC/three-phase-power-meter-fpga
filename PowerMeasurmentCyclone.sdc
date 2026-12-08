# Reloj de la tarjeta: oscilador de 50 MHz en el pin 23.
create_clock -name CLK -period 20.000 [get_ports CLK]
derive_clock_uncertainty

# Entradas y salidas lentas o asincronas (LCD, LEDs, rele, boton, UART y el
# SPI a 1 MHz, que se muestrea a mitad de bit): no se analizan contra el reloj.
set_false_path -from [get_ports {RST FAULT_RESET MISO RX_PIN}]
set_false_path -to [get_ports {LCD_* MOSI CS SCLK TX_PIN RELAY LED_*}]
