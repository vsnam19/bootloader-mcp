# UART bootloader for FRDM-KL46Z (MKL46Z4, Cortex-M0+)

Bare-metal bootloader that receives a Motorola S-record image over UART and programs it into on-chip flash.

## Behaviour

- Starts the application if a valid one is present; otherwise restores the backup copy.
- In boot mode (SW1), backs up the current application before erasing it.
- Receives S-records through an interrupt-driven queue, with the vector table relocated to RAM.
- Verifies each record's checksum.
- Writes the application's reset vector last, so an interrupted update is not treated as a valid image.
- Reports bad records, UART overrun and timeouts; the image can be sent again without resetting.
  After repeated timeouts it restores the backup.

## Configuration

| Item | Value |
|---|---|
| UART | 57600 baud |
| Application region | from `0xA000` (`APP_REGION_START`) |
| Backup region | from `0xE000` (`BACKUP_REGION_START`) |

Region limits are defined in `source/Bootloader.h`.

## Layout

| Path | Contents |
|---|---|
| `source/` | boot logic |
| `drivers/` | UART, flash, GPIO, timer drivers |
| `include/` | S-record parser, record queue |
| `CMSIS/`, `MKL46Z4/` | vendor headers and startup code, under their own licences |
| `*.srec` | sample images for trying an update |

The linker file `MKL46Z256xxx4.icf` is for IAR Embedded Workbench.
