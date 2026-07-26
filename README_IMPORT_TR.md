# ika_ackermann_and_signal_converter

Bu proje, iki yuklenen STM32CubeIDE projesinin birlesik halidir:

- `signal-and-ackermann-converter`: Arac uzerinde denendigi belirtilen gaz PWM -> MCP4728 DAC mantigi.
- `ika_ackermann_and_signal_converter`: Ackermann geometri hesabi, iki lineer aktuator, encoder geri beslemesi ve koruma mantigi.

## CubeIDE import

1. ZIP dosyasini acmak zorunda degilsin.
2. STM32CubeIDE -> `File > Import...`
3. `General > Existing Projects into Workspace`
4. `Select archive file` secip ZIP'i goster.
5. `ika_ackermann_and_signal_converter` projesini secip `Finish` de.
6. `Project > Clean...`, sonra `Build Project` yap.

## Pinler

| Gorev | STM32F407 pini |
|---|---|
| Direksiyon PWM girisi | PA6 / TIM3_CH1 |
| Gaz PWM girisi | PB6 / TIM4_CH1 |
| Sol aktuator encoder H1/H2 | PA15 / PB3 / TIM2 |
| Sag aktuator encoder H1/H2 | PC6 / PC7 / TIM8 |
| Sol BTS7960 RPWM/LPWM | PE9 / PE11 / TIM1_CH1/CH2 |
| Sag BTS7960 RPWM/LPWM | PE13 / PE14 / TIM1_CH3/CH4 |
| MCP4728 SCL/SDA | PB8 / PB9 / I2C1 |
| Merkez onay butonu | PC13, aktif LOW |

Tum sistemlerin GND hatlari ortak olmalidir.

## Calisma sirasi

1. Direksiyonu fiziksel olarak tam duz konuma getir.
2. Sisteme enerji ver.
3. PC13 merkez butonuna bir kez bas.
4. Direksiyon PWM sinyali gecerliyse Ackermann kontrolu aktif olur.
5. Varsayilan guvenlik ayarinda Ackermann hazir/fault yok olmadan gaz DAC cikisi verilmez.

## Birlesimde yapilan kritik duzeltmeler

- `ika_ackermann_and_signal_converter` icindeki TIM4 prescaler `0` idi. 1500 us PWM, 16-bit sayaci tasiriyordu. TIM4 artik 1 MHz sayacak sekilde `Prescaler = 83`.
- MCP4728 paketi, calisan ilk projedeki 12-byte Multi-Write formatina cevrildi.
- TIM2 artik sadece sol aktuator encoderidir; gaz PWM girisi TIM4 uzerindedir. Timer cakismasi yoktur.
- Direksiyon ve gaz PWM timeout kontrolleri ayri tutulur.
- Ackermann aktuator cikislari ile gaz DAC cikislari farkli modullere ayrildi.

## Gaz cikisi

`drive_signal.c`, ilk projedeki davranisi korur:

- 1100 us ve alti -> DAC 0
- 1896 us ve ustu -> DAC 3276
- Aradaki degerler lineer donusturulur
- MCP4728 A/B/C/D kanallarinin dordune ayni deger yazilir
- 100 ms boyunca gecerli gaz PWM gelmezse DAC 0'a cekilir

Bu nedenle ilk projede ileri/geri hangi motor surucu analog giris davranisiyla calisiyorsa, ayni davranis bu projede de korunmustur. ika_ackermann_and_signal_converter icindeki denenmemis DIR pinli ve elektronik diferansiyel gaz bolumu varsayilan akistan cikarilmistir; Ackermann burada direksiyon geometrisini ve aktuatorleri kontrol eder.

## Ilk testte izlenecek debug degiskenleri

CubeIDE Live Expressions:

- `debug_steering_pwm_us`
- `debug_throttle_pwm_us`
- `debug_drive_dac_value`
- `debug_left_stroke_mm`
- `debug_right_stroke_mm`
- `debug_curvature`
- `debug_ika_fault`
- `debug_motion_allowed`
- `debug_drive_signal_valid`
- `debug_drive_status`

## Kalibrasyon

`Core/Inc/ika_config.h` icinde:

- `IKA_PULSES_PER_MM_LEFT/RIGHT`
- `IKA_DIRECTION_SIGN_LEFT/RIGHT`
- direksiyon PWM merkezi ve geometri degerleri
- gaz PWM ve DAC sinirlari

degistirilebilir.

Ilk enerjilendirmede tekerleri yerden kaldir ve lineer aktuatorlerin yonlerini dusuk riskli sekilde kontrol et. Aktuator ters yone gidiyorsa ilgili `IKA_DIRECTION_SIGN_*` degerini `+1` ile `-1` arasinda degistir.
