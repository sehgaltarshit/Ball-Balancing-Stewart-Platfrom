import numpy as np
import matplotlib.pyplot as plt
from scipy.ndimage import convolve
import cv2
import time
import serial

try:
    from picamzero import Camera
    USE_PICAMZERO = True
except ImportError:
    USE_PICAMZERO = False


arduino = serial.Serial('/dev/ttyACM0', 9600, timeout=1)
print('arduino connected')
time.sleep(2)

# ==========================================================
# PARAMÈTRES DE LA BALLE ORANGE (HSV & RAYON)
# ==========================================================

# Plage HSV mesurée sur la balle orange vif (Teinte H: 5..22, Saturation S: 130..255, Valeur V: 180..255)
LOWER_ORANGE = np.array([5, 130, 180])
UPPER_ORANGE = np.array([22, 255, 255])



# Rayon apparent de la balle en pixels (env. 50-75 px selon la distance à la caméra)
BALL_RADIUS = 40


def grayscale(img):
    # Formule adaptée au format BGR d'OpenCV (B=0, G=1, R=2)
    gray = 0.114 * img[:, :, 0] + 0.587 * img[:, :, 1] + 0.299 * img[:, :, 2]
    denom = gray.max() - gray.min()
    if denom == 0:
        return np.zeros_like(gray, dtype=np.uint8)
    gray = 255 * (gray - gray.min()) / denom
    return gray.astype(np.uint8)


def orangeMask(img):
    # Conversion BGR -> HSV pour isoler la couleur orange de la balle du fond et des câbles
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOWER_ORANGE, UPPER_ORANGE)

    return mask


def edgeDetect(img):
    kernel = np.array([[-1, -1, -1], [-1, 8, -1], [-1, -1, -1]])
    return convolve(img.astype(float), kernel, mode='nearest')


def boxBlur(img):
    kernel = np.array([[1, 1, 1], [1, 1, 1], [1, 1, 1]])
    return convolve(img.astype(float), kernel, mode='nearest')


def gaussianBlur(img):
    sigma = 10
    p1 = (1 / np.sqrt(2 * np.pi) * sigma) * np.exp(-1 / sigma**2)
    p2 = (1 / np.sqrt(2 * np.pi) * sigma) * np.exp(-2 / sigma**2)
    kernel = np.array([[p2, p1, p2], [p1, 1, p1], [p2, p1, p2]])
    return convolve(img.astype(float), kernel, mode='nearest')


def rescale(img):
    min_val = img.min()
    max_val = img.max()
    if max_val - min_val == 0:
        return np.zeros_like(img, dtype=np.uint8)
    return (255 * (img - min_val) / (max_val - min_val)).astype(np.uint8)


def threshold(img, threshVal):
    Img = np.where(img >= threshVal, 0, 255).astype(np.uint8)
    return Img


def HoughLine(img):
    M, N = np.shape(img)
    max_val = np.max(img)
    IMG = np.zeros([180, 360])

    for i in range(M):
        for j in range(N):
            if img[i, j] == max_val:
                for k in range(180):
                    rho = -int(-i * np.sin(k * np.pi / 180) + j * np.cos(k * np.pi / 180))
                    IMG[k, rho] = IMG[k, rho] + 1

    return IMG


def downsample(img, scale):
    M, N = np.shape(img)
    factor = int(1 / scale)
    M2, N2 = M // factor, N // factor
    IMG = img[:M2 * factor, :N2 * factor]
    return IMG.reshape(M2, factor, N2, factor).mean(axis=(1, 3))


def houghTransformCircle(Img, radius, scale):
    M, N = Img.shape
    factor = 1 / scale
    r = radius * scale
    Acc = np.zeros((M, N), dtype=np.int32)

    ys, xs = np.nonzero(Img)           # edge pixels: shape (E,)
    if len(xs) == 0:
        return Acc, N * factor / 2, M * factor / 2, 0

    # candidate center x: all columns -> shape (N,)
    cx = np.arange(N)

    # for each edge pixel, compute diff for all cx at once
    # xs: (E,), cx: (N,) -> diff: (E, N)
    diff = r**2 - (cx[np.newaxis, :] - xs[:, np.newaxis])**2
    valid = diff >= 0                  # mask: (E, N)

    sqrt_diff = np.where(valid, np.sqrt(np.maximum(diff, 0)), -1)

    # upper arc: cy = y0 + sqrt(diff)
    cy_upper = (ys[:, np.newaxis] + sqrt_diff).astype(int)
    # lower arc: cy = y0 - sqrt(diff)
    cy_lower = (ys[:, np.newaxis] - sqrt_diff).astype(int)

    for cy_arr in [cy_upper, cy_lower]:
        mask = valid & (cy_arr >= 0) & (cy_arr < M)
        np.add.at(Acc, (cy_arr[mask], np.broadcast_to(cx, (len(xs), N))[mask]), 1)

    maxx = np.max(Acc)
    cy_idx, cx_idx = np.where(Acc == maxx)

    return Acc, np.mean(cx_idx) * factor, np.mean(cy_idx) * factor, maxx


def detectBall(frame, radius=BALL_RADIUS):
    # Utilise le masque de couleur orange au lieu de grayscale() pour ignorer le fond
    imgCircle = orangeMask(frame)
    scale = 0.5
    imgCircleDownsampled = downsample(imgCircle, scale)
    imgCircleFinal = gaussianBlur(imgCircleDownsampled)
    imgEdgeCircle = edgeDetect(imgCircleFinal)
    imgEdgeCircle = rescale(imgEdgeCircle)
    imgEdgeCircle = threshold(imgEdgeCircle, 95)
    acc, x0, y0, votes = houghTransformCircle(imgEdgeCircle, radius, scale)

    return x0, y0


# ==========================================================
# INITIALISATION CAMÉRA (PICAMZERO SUR RASPBERRY PI OU OPENCV)
# ==========================================================

if USE_PICAMZERO:
    cam = Camera()
    # Réduire la résolution pour garder un traitement fluide en direct sur Raspberry Pi
    cam.still_size = (640, 480)
    cap = None
else:
    source = 0  # Webcam USB ou chemin vers un fichier vidéo
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f"Impossible d'ouvrir la source vidéo : {source}")


# ==========================================================
# TRAITEMENT & AFFICHAGE EN DIRECT DANS UNE FENÊTRE
# ==========================================================

frameCount = 0
windowName = "Suivi de la balle en direct (Appuyez sur 'q' pour quitter)"
cv2.namedWindow(windowName, cv2.WINDOW_NORMAL)

while True:
    if USE_PICAMZERO:
        # capture_array() renvoie une image RGB -> conversion en BGR pour OpenCV
        frame_rgb = cam.capture_array()
        frame = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    else:
        ret, frame = cap.read()
        if not ret:
            break

    frameCount += 1
    t1 = time.perf_counter()

    # Détection des coordonnées de la balle
    x, y = detectBall(frame, radius=BALL_RADIUS)

    t2 = time.perf_counter()
    runtime = (t2 - t1) * 1000

    # ======================================================
    # AFFICHAGE DES COORDONNÉES ET DU CERCLE SUR LA FENÊTRE
    # ======================================================

    # Point central
    cv2.circle(frame, (int(x), int(y)), 5, (0, 0, 255), -1)

    # Cercle détecté
    cv2.circle(frame, (int(x), int(y)), BALL_RADIUS, (0, 255, 0), 2)

    # Bandeau semi-transparent pour rendre les coordonnées bien lisibles
    overlay = frame.copy()
    cv2.rectangle(overlay, (10, 10), (430, 140), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.5, frame, 0.5, 0, frame)

    # Coordonnées (X, Y) en direct
    cv2.putText(
        frame,
        f"Coordonnees: X={int(x)}, Y={int(y)}",
        (20, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        (0, 255, 255),
        2
    )
    print('hi')
    arduino.write(f"{x},{y}\n".encode())

    # Temps de calcul par image
    cv2.putText(
        frame,
        f"Temps: {runtime:.1f} ms ({1000 / max(runtime, 1e-3):.1f} FPS)",
        (20, 85),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (255, 255, 255),
        2
    )

    # Numéro de frame
    cv2.putText(
        frame,
        f"Frame: {frameCount} (Touche 'q' pour quitter)",
        (20, 125),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (200, 200, 200),
        2
    )

    # Affichage en direct dans la fenêtre OpenCV
    cv2.imshow(windowName, frame)

    # Attendre 1 ms et quitter si la touche 'q' ou Échap (27) est pressée
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q') or key == 27:
        break

# ==========================================================
# CLEANUP
# ==========================================================

if cap is not None:
    cap.release()
cv2.destroyAllWindows()
