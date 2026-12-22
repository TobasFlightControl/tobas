# FC301 boot configuration (Compute Module 5)

Apply these files after the [common Raspberry Pi setup](../raspbian/README.md).
The FC301 configuration replaces the common `/boot/firmware/config.txt` and
preserves `cmdline.txt`. It requires the Tobas real-time kernel
`kernel8_rt.img` and the standard Raspberry Pi overlays on the boot partition.

## Build and install on the CM5

Keep the propellers removed during setup. Check that the firmware partition
is mounted and save the current configuration before installing.

```bash
cd debian/fc301
sudo apt install make device-tree-compiler
make
findmnt /boot/firmware
diff -u /boot/firmware/config.txt boot/firmware/config.txt
```

Review the differences and preserve any required local settings. Then run

```bash
sudo cp -a /boot/firmware/config.txt "/boot/firmware/config.txt.bak.$(date +%Y%m%d-%H%M%S)"
sudo make install
sudo reboot
```

The install target copies the compiled overlays to `/boot/firmware/overlays/`
before replacing `config.txt`. The two `dtoverlay=tobas-fc301-*` entries
select the corresponding `.dtbo` files at boot. To roll back, restore the
saved configuration as `config.txt` and reboot.

## Stage an image on a build host

With the same build dependencies, run from `debian/fc301` and set `DESTDIR`
to the root of the target filesystem. For a mounted image, mount its boot
partition at `$DESTDIR/boot/firmware` first.

```bash
make install DESTDIR=/mnt/rootfs
```

Staging also works in an empty directory. Ensure the final image includes
the kernel and standard overlays separately. Run `make clean` to remove
local build products.

## GPIO assignments

| Function                                | BCM GPIO               |
| --------------------------------------- | ---------------------- |
| UART1 (GNSS TX/RX)                      | 0, 1                   |
| I2C1 (onboard SDA/SCL, 400 kHz)         | 2, 3                   |
| UART2 (TX/RX)                           | 4, 5                   |
| I2C3 (general-purpose SDA/SCL, 100 kHz) | 6, 7                   |
| SPI0 (CS0, MISO, MOSI, SCLK)            | 8, 9, 10, 11           |
| UART4 (TX/RX)                           | 12, 13                 |
| PWM0 channel 2 (buzzer)                 | 14                     |
| UART0 (S.BUS RX only)                   | 15                     |
| SPI1 (CS2, CS1, CS0, MISO, MOSI, SCLK)  | 16, 17, 18, 19, 20, 21 |

SPI0 CS1 is disabled to free GPIO7 for I2C3. UART0 uses only RX to free
GPIO14 for PWM. The boot configuration does not start any sensor or buzzer drivers.

## Verify after reboot

```bash
pinctrl get 6-8
pinctrl get 14-15
ls /dev/i2c-{1,3} /dev/spidev0.0 /dev/spidev1.{0,1,2} /dev/ttyAMA{0,1,2,4}
```

Expect SDA3 and SCL3 on GPIO6 and GPIO7, PWM0 channel 2 on GPIO14,
and RXD0 on GPIO15. Check that `/dev/spidev0.1` is absent.
