; nil = CAN1 (firmware bitrate), t = CAN2 (S31 TwinCAN pins, kbit/s)
(define use-can2 nil)
(define can2-tx 42)
(define can2-rx 40)
(define can2-rate 500)

(define opened nil)
(define line (bufcreate 26))
(define used 0)
(define hex "0123456789ABCDEF")
(define digit (bufcreate 256))
(bufclear digit 255)
(looprange i 0 16 (bufset-u8 digit (bufget-u8 hex i) i))
(looprange i 0 6 (bufset-u8 digit (+ \#a i) (+ 10 i)))

(defun channel (enable) {
    (if use-can2 {
        (if enable (can2-start can2-tx can2-rx can2-rate) (can2-stop))
        (can2-use-vesc (not enable))
    } {
        (if enable (can-start) (can-stop))
        (can-use-vesc (not enable))
    })
    (event-enable (if use-can2 'event-can2-sid 'event-can-sid) (if enable 1 0))
    (event-enable (if use-can2 'event-can2-eid 'event-can-eid) (if enable 1 0))
    (setq opened enable)
    [13]
})

(defun send-frame (ext) {
    (var pos (if ext 9 4))
    (var dlc (bufget-u8 line pos))
    (var id 0u32)
    (looprange i 1 pos (setq id (+ (shl id 4) (bufget-u8 line i))))
    (if (and (<= id (if ext 0x1FFFFFFFu32 0x7FF))
             (<= dlc 8) (= used (+ pos 1 (* 2 dlc)))) {
        (var data (bufcreate dlc))
        (looprange i 0 dlc {
            (var j (+ pos 1 (* 2 i)))
            (bufset-u8 data i (+ (shl (bufget-u8 line j) 4) (bufget-u8 line (+ j 1))))
        })
        (var ok (if use-can2
            (if ext (can2-send-eid id data) (can2-send-sid id data))
            (if ext (can-send-eid id data) (can-send-sid id data))))
        (if ok (if ext [\#Z 13] [\#z 13]))
    })
})

(defun command () {
    (var cmd (bufget-u8 line 0))
    (cond
        ((and opened (= cmd \#t) (>= used 5)) (send-frame nil))
        ((and opened (= cmd \#T) (>= used 10)) (send-frame t))
        ((!= used 1) nil)
        ((= cmd \#V) [\#V 48 49 48 48 13])
        ((= cmd \#N) {
            (var mac (get-mac-addr))
            (var sn (str-from-n (+ (* (ix mac 4) 256) (ix mac 5)) "N%04X"))
            (bufset-u8 sn 5 13)
            sn
        })
        ((and (= cmd \#O) (not opened)) (channel t))
        ((and (= cmd \#C) opened) (channel nil)))
})

(defun parse (data)
    (looprange i 0 (buflen data) {
        (var b (bufget-u8 data i))
        (cond
            ((= b 13) {
                (match (trap (command))
                    ((exit-ok (? reply)) (usb-write (if reply reply [7])))
                    (_ (usb-write [7])))
                (setq used 0)
            })
            ((and (>= used 0) (< used (buflen line))) {
                (var v (if (= used 0) b (bufget-u8 digit b)))
                (if (= v 255) (setq used -1) {
                    (bufset-u8 line used v)
                    (setq used (+ used 1))
                })
            })
            (t (setq used -1)))
    }))

(defun receive-frame (id data ext)
    (if opened {
        (var pos (if ext 9 4))
        (var dlc (buflen data))
        (var out (bufcreate (+ pos 2 (* 2 dlc))))
        (bufcpy out 0 (str-from-n id (if ext "T%08X" "t%03X")) 0 pos)
        (bufset-u8 out pos (+ 48 dlc))
        (looprange i 0 dlc {
            (var b (bufget-u8 data i))
            (bufset-u8 out (+ pos 1) (bufget-u8 hex (shr b 4)))
            (bufset-u8 out (+ pos 2) (bufget-u8 hex (bitwise-and b 15)))
            (setq pos (+ pos 2))
        })
        (bufset-u8 out (+ pos 1) 13)
        (usb-write out)
    }))

(defun slcan ()
    (loopwhile t
        (recv
            ((event-usb-rx (? data)) (parse data))
            ((event-can-sid (? id) . (? data)) (receive-frame id data nil))
            ((event-can-eid (? id) . (? data)) (receive-frame id data t))
            ((event-can2-sid (? id) . (? data)) (receive-frame id data nil))
            ((event-can2-eid (? id) . (? data)) (receive-frame id data t))
            (_ nil))))

(event-register-handler (spawn slcan))
(event-enable 'event-usb-rx)
