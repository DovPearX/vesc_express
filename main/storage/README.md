# LispBM storage

VESC Tool and LispBM share one filesystem. Paths are relative to its root.
Omit the pin or slot arguments to use board defaults. Mounting SDSPI, NAND
or SPIFFS may format the medium on failure. Finish transfers before switching.

```lisp
(f-mount 'sdspi [mosi miso sck cs [kHz]])
(f-mount 'sdmmc [slot width [kHz]])
(f-mount 'nand [mosi miso sck cs [kHz]])
(f-mount 'spiffs)

(f-unmount)                         ; closes open files
(f-info)                            ; (free-bytes total-bytes)

(f-open path mode)                  ; handle or nil
(f-close handle)
(f-read handle bytes)               ; byte array or nil at EOF
(f-readline handle limit)           ; limit includes the NUL terminator
(f-write handle data [offset [length]])
(f-sync handle)

(f-tell handle)                     ; byte offset
(f-seek handle position)            ; negative offsets are relative to EOF
(f-size path-or-handle)             ; bytes or -1

(f-ls path [count [offset]] ['size]) ; use "" for the root
(f-mkdir path)                      ; unavailable on SPIFFS
(f-rm path)                         ; recursive
(f-rename old-path new-path)
```
