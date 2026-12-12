(define use-cdc t)
(define use-can2 nil)
(define can2-tx 42)
(define can2-rx 40)
(define can2-rate 500)
(define serial-number
    (if use-cdc 1
        (match (trap (get-mac-addr))
            ((exit-ok (? mac)) (+ (* (ix mac 4) 256) (ix mac 5)))
            (_ 1))))

(define active nil)
(define line (bufcreate 26))
(define used 0)
(define hex "0123456789ABCDEF")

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
    (if use-can2 {
        (if enable (can2-start can2-tx can2-rx can2-rate) (can2-stop))
        (can2-use-vesc (not enable))
    } {
        (if enable (can-start) (can-stop))
        (can-use-vesc (not enable))
    })
    (var on (if enable 1 0))
    (event-enable (if use-can2 'event-can2-sid 'event-can-sid) on)
    (event-enable (if use-can2 'event-can2-eid 'event-can-eid) on)
    (setq active enable)
    [13]
})

(defun set-rate (i)
    (if (and (<= i 8) (!= i 7)) {
        (if use-can2
            (setq can2-rate (ix '(10 20 50 100 125 250 500 nil 1000) i))
            (conf-set 'can-baud-rate (ix '(4 5 6 8 0 1 2 nil 3) i)))
        [13]
    }))

(defun hex-digit (b)
    (cond
        ((and (>= b \#0) (<= b \#9)) (- b \#0))
        ((and (>= b \#A) (<= b \#F)) (+ 10 (- b \#A)))
        ((and (>= b \#a) (<= b \#f)) (+ 10 (- b \#a)))))

(defun read-hex (pos count) {
    (var value 0u32)
    (looprange i pos (+ pos count)
        (setq value (+ (shl value 4) (bufget-u8 line i))))
    value
})

(defun send-frame (ext) {
    (var pos (if ext 9 4))
    (var id (read-hex 1 (- pos 1)))
    (var len (bufget-u8 line pos))
    (if (and (<= id (if ext 0x1FFFFFFFu32 0x7FF))
             (<= len 8) (= used (+ pos 1 (* 2 len)))) {
        (var data (bufcreate len))
        (looprange i 0 len
            (bufset-u8 data i (read-hex (+ pos 1 (* 2 i)) 2)))
        (var ok (if use-can2
            (if ext (can2-send-eid id data) (can2-send-sid id data))
            (if ext (can-send-eid id data) (can-send-sid id data))))
        (if ok (if ext [\#Z 13] [\#z 13]))
    })
})

(defun receive-frame (id data ext)
    (if active {
        (var pos (if ext 9 4))
        (var len (buflen data))
        (var out (bufcreate (+ pos 2 (* 2 len))))
        (bufcpy out 0 (str-from-n id (if ext "T%08X" "t%03X")) 0 pos)
        (bufset-u8 out pos (+ \#0 len))
        (looprange i 0 len {
            (var b (bufget-u8 data i))
            (bufset-u8 out (+ pos 1) (bufget-u8 hex (shr b 4)))
            (bufset-u8 out (+ pos 2) (bufget-u8 hex (bitwise-and b 15)))
            (setq pos (+ pos 2))
        })
        (bufset-u8 out (+ pos 1) 13)
        (send-usb out)
    }))

(defun command () {
    (var cmd (bufget-u8 line 0))
    (cond
        ((= used 0) [13])
        ((and active (= cmd \#t) (>= used 5)) (send-frame nil))
        ((and active (= cmd \#T) (>= used 10)) (send-frame t))
        ((and (not active) (= cmd \#S) (= used 2)) (set-rate (bufget-u8 line 1)))
        ((!= used 1) nil)
        ((= cmd \#V) [\#V \#0 \#1 \#0 \#0 13])
        ((= cmd \#N) {
            (var sn (str-from-n serial-number "N%04X"))
            (bufset-u8 sn 5 13)
            sn
        })
        ((= cmd \#O) (if active [13] (channel t)))
        ((= cmd \#C) (if active (channel nil) [13])))
})

(defun parse-byte (b) {
    (var digit (if (= used 0) b (hex-digit b)))
    (cond
        ((= b 13) {
            (match (trap (command))
                ((exit-ok (? reply)) (send-usb (if reply reply [7])))
                (_ (send-usb [7])))
            (setq used 0)
        })
        ((and digit (>= used 0) (< used (buflen line))) {
            (bufset-u8 line used digit)
            (setq used (+ used 1))
        })
        (t (setq used -1)))
})

(defun parse (data count)
    (looprange i 0 count (parse-byte (bufget-u8 data i))))

(defun slcan () {
    (var rx (if use-cdc (bufcreate 128)))
    (loopwhile t
        (recv
            (event-usb-cdc-rx (parse rx (usb-cdc-read rx (buflen rx))))
            ((event-usb-rx (? data)) (parse data (buflen data)))
            ((event-can-sid (? id) . (? data)) (receive-frame id data nil))
            ((event-can-eid (? id) . (? data)) (receive-frame id data t))
            ((event-can2-sid (? id) . (? data)) (receive-frame id data nil))
            ((event-can2-eid (? id) . (? data)) (receive-frame id data t))
            (_ nil)))
})

(if (or (not use-cdc)
        (usb-cdc-start 0xCAFE 0x4012 "LispBM" "CDC SLCAN" (str-from-n serial-number "%04X"))) {
    (event-register-handler (spawn slcan))
    (event-enable (if use-cdc 'event-usb-cdc-rx 'event-usb-rx))
})
