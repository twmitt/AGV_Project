from pathlib import Path


def decode_qr(image):
    """Decode QR from a BGR/gray ndarray or image path; report explicit failure reason."""
    try:
        import cv2
    except ImportError:
        return {'success': False, 'content': None, 'reason': 'opencv_unavailable'}
    if isinstance(image, (str, Path)):
        image=cv2.imread(str(image))
        if image is None:
            return {'success':False,'content':None,'reason':'image_read_failed'}
    if image is None or getattr(image,'size',0)==0:
        return {'success':False,'content':None,'reason':'empty_image'}
    detector=cv2.QRCodeDetector()
    content, points, _=detector.detectAndDecode(image)
    if content:
        return {'success':True,'content':content,'reason':'ok'}
    if points is None:
        return {'success':False,'content':None,'reason':'not_detected'}
    return {'success':False,'content':None,'reason':'decode_failed'}
