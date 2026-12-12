; HW_USE_USB_RAW. Wait 5 s after the last VESC request before testing echo.
(defun usb-echo ()
    (loopwhile t
        (recv
            ((event-usb-rx (? data)) (usb-write data))
            (_ nil))))

(event-register-handler (spawn usb-echo))
(event-enable 'event-usb-rx)
