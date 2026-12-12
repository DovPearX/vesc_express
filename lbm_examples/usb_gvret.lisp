(define use-cdc t)
(define rates '(125000 250000 500000 1000000 10000 20000 50000 75000 100000))

(define active nil)
(define packet (bufcreate 17))
(define used 0)
(define needed 2)

(defun send-usb (data)
    (if (not use-cdc) (usb-write data) {
        (var len (buflen data))
        (var pos 0)
        (loopwhile (< pos len) {
            (var n (usb-cdc-write data (- len pos) pos))
            (if (= n 0) (sleep 0.001) (setq pos (+ pos n)))
        })
    }))

(defun channel (enable) {
    (if enable (can-start) (can-stop))
    (can-use-vesc (not enable))
    (var on (if enable 1 0))
    (event-enable 'event-can-sid on)
    (event-enable 'event-can-eid on)
    (setq active enable)
})

(defun setup-can (settings) {
    (var rate (bitwise-and settings 0x0FFFFFFFu32))
    (var enable (= (bitwise-and settings 0x60000000u32) 0x40000000u32))
    (var index -1)
    (looprange i 0 (length rates)
        (if (= rate (ix rates i)) (setq index i)))
    (if (>= index 0) (conf-set 'can-baud-rate index))
    (channel (and enable (>= index 0)))
})

(defun send-frame () {
    (var raw (bufget-u32 packet 2 'little-endian))
    (var ext (>= raw 0x80000000u32))
    (var id (bitwise-and raw 0x7FFFFFFFu32))
    (var len (bufget-u8 packet 7))
    (if (and active (= (bufget-u8 packet 6) 0)
             (<= id (if ext 0x1FFFFFFFu32 0x7FF))) {
        (var data (bufcreate len))
        (bufcpy data 0 packet 8 len)
        (if ext (can-send-eid id data) (can-send-sid id data))
    })
})

(defun receive-frame (id data ext)
    (if active {
        (var len (buflen data))
        (var out (bufcreate (+ 12 len)))
        (bufset-u8 out 0 0xF1)
        (bufset-u32 out 2 (* (systime) 1000u32) 'little-endian)
        (bufset-u32 out 6 (if ext (bitwise-or id 0x80000000u32) id) 'little-endian)
        (bufset-u8 out 10 len)
        (bufcpy out 11 data 0 len)
        (send-usb out)
    }))

(defun command (cmd)
    (cond
        ((= cmd 0) (send-frame))
        ((= cmd 1) {
            (var time [0xF1 1 0 0 0 0])
            (bufset-u32 time 2 (* (systime) 1000u32) 'little-endian)
            (send-usb time)
        })
        ((= cmd 5) (setup-can (bufget-u32 packet 2 'little-endian)))
        ((= cmd 6) {
            (var buses [0xF1 6 0 0 0 0 0 0 0 0 0 0])
            (bufset-u8 buses 2 (if active 1 0))
            (bufset-u32 buses 3 (ix rates (conf-get 'can-baud-rate)) 'little-endian)
            (send-usb buses)
        })
        ((= cmd 7) (send-usb [0xF1 7 1 0 0 0 0 0]))
        ((= cmd 9) (send-usb [0xF1 9 0xDE 0xAD]))
        ((= cmd 12) (send-usb [0xF1 12 1]))
        ((= cmd 13) (send-usb [0xF1 13 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0]))))

(defun parse-byte (b)
    (if (or (> used 0) (= b 0xF1)) {
        (if (< used (buflen packet)) (bufset-u8 packet used b))
        (setq used (+ used 1))

        (if (= used 2)
            (setq needed (cond
                ((or (= b 0) (= b 20)) 9)
                ((= b 5) 10)
                (t 2))))
        (if (and (= used 8) (= needed 9)) {
            (var len (if (= (bufget-u8 packet 1) 20) (bitwise-and b 0x7F) b))
            (setq needed (+ 9 len))
        })

        (if (= used needed) {
            (setq used 0)
            (if (<= needed (buflen packet)) (command (bufget-u8 packet 1)))
        })
    }))

(defun parse (data count)
    (looprange i 0 count (parse-byte (bufget-u8 data i))))

(defun gvret () {
    (var rx (if use-cdc (bufcreate 128)))
    (loopwhile t
        (recv
            (event-usb-cdc-rx (parse rx (usb-cdc-read rx (buflen rx))))
            ((event-usb-rx (? data)) (parse data (buflen data)))
            ((event-can-sid (? id) . (? data)) (receive-frame id data nil))
            ((event-can-eid (? id) . (? data)) (receive-frame id data t))
            (_ nil)))
})

(if (or (not use-cdc)
        (usb-cdc-start 0xCAFE 0x4013 "LispBM" "CDC GVRET" "GVRET001")) {
    (event-register-handler (spawn gvret))
    (event-enable (if use-cdc 'event-usb-cdc-rx 'event-usb-rx))
    (channel t)
})
