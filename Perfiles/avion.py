import math
import time
from pathlib import Path

import cv2
import numpy as np

#%%%%%%%%%%%%%%%%%%%%%% Lista de parámetros %%%%%%%%%%%%%%%%%%%%%%#

#Máximo del recorte que se procesará para la detección
LADO_MAX = 240
#Esto es para ubicar el centro del avión, se usará para identificar
#el "grosor" de una zona para efectivamente ser el centro
NUCLEO_CENTRO =0.5
#Holgura de la ventana aprendida del avión
HOLGURA_VENTANA = 0.15
#Suavizado exponencial: 1.0 es sin suavizar y 0.3 suaviza suavemente
ALFA_SUAVIZADO = 0.5
#Cuadros de detección antes de reiniciar el suavizado (o, mejor dicho
#, antes de terminar el seguimiento)
PERDIDOS_REINICIAR_SUAVIZADO = 5
PERDIDOS_TERMINAR_SEGUIMIENTO = 30

VISUALIZAR_MASCARAS = False #solo para mostrar o no las máscaras
KERNEL3 = np.ones((3,3), dtype=np.uint8) #Matriz núcleo de 3x3

#El rojo se parte en dos extremos en HSV. Hay que desplazarlo
#en 90 para que quede en continuo
LUT_TONO = np.array([(i+90)%180 for i in range (256)], dtype=np.uint8)

#Color por defecto del avión (es un rojo bien exigente)
#H 172-8, S>=120, V>=70
COLOR_ROJO={"h_lo":82,"h_hi": 98, "s_lo":120, "v_lo":70}

def red_mask(frame, color):
    #Usamos hsv para diferenciar los pixeles rojos
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    #Separamos los canales HSV
    h, s, v = cv2.split(hsv) 
    h = cv2.LUT(h, LUT_TONO)#Y luego hacemos que el rojo quede en continuo

    #Creamos la máscara binaria juntando los canales
    #La binarización se hace con un 1 si es rojo un 0 si no lo es
    mascara = cv2.inRange(h,color["h_lo"], color["h_hi"])
    mascara &= cv2.inRange(s, color["s_lo"], 255)
    mascara &= cv2.inRange(v, color["v_lo"], 255)

    #Eliminamos píxeles sueltos con una apertura de 3x3
    return cv2.morphologyEx(mascara, cv2.MORPH_OPEN,KERNEL3)

def calibracion_rojo(bgr):
    #La idea de esta función es deducir los parámetros del avión a partir de sus pixeles
    hsv = cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
    tono = (hsv[:, :,0].astype(np.uint16)+90)%180
    sat =hsv[:, :,1] #Saturación del pixel
    val=hsv[:, :,1] #Brillo del pixel

    #Ignoramos el fondo blanco o saturado
    validos = (sat>=80) & (val>=40)
    if np.count_nonzero(validos) < 30:
        return None
    #Recuperamos solo los valores validados
    tono, sat, val = tono[validos], sat[validos], val[validos]
    h_lo, h_hi = np.percentile(tono, [3,97])
    s_lo = np.percentile(sat, 3)
    v_lo = np.percentile(val,3)
    return {
        "h_lo":int(max(0, h_lo-6)),
        "h_hi":int(max(179,h_hi+6)),
        "s_lo":int(max(60,s_lo-15)),
        "v_lo":int(max(30,v_lo-15)),
    }

def punto(binary_mask, fila, columna):
    #Esta función es para descartar pixeles que no pertenecen al cuerpo del avión
    #(Como por ejemplo, algún objeto adicional rojo o las mismas cintas que están
    #puestas en el soporte del avión)
    _, componentes = cv2.connectedComponents(binary_mask.astype(np.uint8))
    etiqueta = componentes[fila, columna] #Arreglo con los valores de los pixeles
    #de la región. Si la etiqueta entera es cero, significa que no detecamos rojo
    if etiqueta == 0: 
        return None
    #Entonces, devolvemos la región que igualó la etiqueta
    return (componentes == etiqueta).astype(np.uint8)*255

def geometria(region):
    #Distancia de un pixel blanco al negro más cercano
    distancia = cv2.distanceTransform(region, cv2.DIST_L2,5)
    #Radio de pixeles blancos
    radio = float(distancia.max())
    if radio < 2:
        return None

    #Posición del pixel con mayor valor
    fila, columna = np.unravel_index(distancia.argmax(), distancia.shape)
    #Construcción del núcleo al rededor de ese punto: La idea es crear
    #la máscara que filtra los pixeles que existan hasta el negro más cercano
    kernel = punto(distancia >= NUCLEO_CENTRO*radio, fila, columna)
    if kernel is None:
        return None

    #Ya tenemos la región donde están los píxeles negros, su centro y su radio
    #ahora calculamos el centro de masa
    m = cv2.moments(kernel, binaryImage=True)
    if m["m00"] == 0:
        return None
    #Calculamos el centroide a partir de las coordenadas del centro de masa
    centro = (m["m10"]/m["m00"],m["m01"]/m["m00"])
    return radio, centro, (fila,columna)

def obtener_contorno(mask):
    #Contorno de la máscara
    contornos, _ = cv2.findContours(mask,cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contornos:
        return None
    #Priorizamos el contorno máximo
    contorno = max(contornos, key=cv2.contourArea)
    region = np.zeros_like(mask) ##Núcleo con las proporciones de la máscara
    cv2.drawContours(region, [contorno],-1, 255, cv2.FILLED) #Dibujamos el contorno de la máscara
    #Esto es opcional, podríamos no mostrar la máscara sin ningún problema

    geometry = geometria(region) #Geometría a partir del núcleo creado
    #Si no se obtiene nada, se retorna nada
    if geometry is None:
        return None
    #Sacamos el radio y las coordenadas del centro del objeto
    radio, (cx,cy), _ = geometry

    #Coordenadas del rectángulo
    x, y, l, h = cv2.boundingRect(contorno)
    #A partir del radio, el centro y las coordenadas del contorno,
    #retornamos los respectivos valores para aplicar la bounding box sobre el objeto
    return {
        "izq": (cx-x)/radio,
        "der": (x+l-cx)/radio,
        "arriba": (cy-y)/radio,
        "abajo": (y+h-cy)/radio
    }

#Y con dichas coordenadas, creamos la caja que recalca el objeto y su seguimiento
def ventana(region, geom, proporcion):
    radio, (cx, cy), (fila,columna) = geom 
    holgura = radio*(1 + HOLGURA_VENTANA) #Holgura aplicada a la ventana en función
    #al radio de la región de píxeles blancos

    x0 = max(0, int(cx-proporcion["izq"]*holgura))
    x1 = max(0,int(cx+proporcion["der"]*holgura)+1)
    y0 = max(0, int(cy-proporcion["arriba"]*holgura))
    y1 = max(0, int(cy+proporcion["abajo"]*holgura)+1)

    window = np.zeros_like(region)
    window[y0:y1, x0:x1] = 255
    #Recorte de la región del tamaño de la ventana
    corte = cv2.bitwise_and(region, ventana)
    return punto(corte, fila, columna)

#Ahora queda elegir al mejor candidato a partir de su centroide
def centroide(contorno):
    m = cv2.moments(contorno)
    if m["m00"] == 0:
        x, y, l, h = cv2.boundingRect(contorno)
        return np.array([x+l/2, y+h/2])
    return np.array([m["m10"]/m["m00"], m["m01"]/m["m00"]])

#Clase para evitar que la cámara detecte a otro objeto rojo mientras está grabando
#Cabe mencionarse que, sin seguimiento, únicamente elige el contorno más grande
class Seguidor:

    def __init__(self):
        self.reiniciar()

    def reiniciar(self):
        self.perdidos = 0.0
        self.centro = None
        self.diagonal = 0.0

    def find_best_target(self, mascara):
        #Para la elección del mejor objeto, priorizamos el área mayor
         #Calculamos el contorno del objeto
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        #Límite de la escala con la resolución del video
        min_area = mascara.size*0.001
        #Juntamos a los posibles candidatos en función de sus formas (contornos)
        #Además verifica por rango de área mínima
        contornos = [c for c in contornos if cv2.contourArea(c) >= min_area]
        #Si los contornos llegan a no cumplir los requisitos, descartamos
        if not contornos:
            return None
        if self.centro is None:
            return max(contornos, key=cv2.contourArea)

        #La región por donde buscamos el avión va a crecer a medida que lo alejamos
        #así que debemos editarla
        radio = max(2.5*self.diagonal, 60)*(1+0.2*self.perdidos)
        #Buscamos al mejor candidato y a la mejor distancia
        mejor_cand, mejor_dist = None, radio
        for c in contornos:
            d = float(np.linalg.norm(centroide(c)-self.centro))
            #La elección es en base a la distancia menor
            if d <= mejor_dist:
                mejor_cand, mejor_dist = c,d 
        #Devolvemos el mejor candidato
        return mejor_cand

    def confirmacion(self,centro,tam):
        self.diagonal = math.hypot(*tam)
        self.centro = np.array(centro)
        self.perdidos = 0

    def perder_seguimiento(self):
        self.perdidos += 1
        if self.perdidos >= PERDIDOS_TERMINAR_SEGUIMIENTO:
            self.reiniciar()


def analizar_objetivo(frame, mascara, candidato, proporciones):
    x, y, ancho, alto = cv2.boundingRect(candidato)
    margen = max(8, round(0.08 * max(ancho, alto)))

    # Mismo recorte de la máscara en la imagen colorida
    x0 = max(0, x - margen)
    y0 = max(0, y - margen)
    x1 = min(frame.shape[1], x + ancho + margen)
    y1 = min(frame.shape[0], y + alto + margen)

    corte = frame[y0:y1, x0:x1]
    mascara_local = mascara[y0:y1, x0:x1]
    alto_original, ancho_original = mascara_local.shape

    #Para no confundir el objeto de interés, lo aislamos respecto a otros elementos 
    #que tengan el mismo color
    desplazamiento = np.array([x0, y0], dtype=np.int32)
    contorno_local = candidato - desplazamiento

    region = np.zeros_like(mascara_local)
    cv2.drawContours(region, [contorno_local], -1, 255, cv2.FILLED)
    region = cv2.bitwise_and(region, mascara_local)

    # Reducir el costo de ciertas operaciones que son muy costosas
    # (en caso contrario, podría producirse mucho delay en la cámara)
    #La idea de esto era eliminar una función que consumía demasiado
    escala = min(1.0, LADO_MAX / max(ancho_original, alto_original))
    ancho_proc = max(1, round(ancho_original * escala))
    alto_proc = max(1, round(alto_original * escala))
    tam_proc = (ancho_proc, alto_proc)

    if escala < 1.0:
        corte = cv2.resize(corte, tam_proc, interpolation=cv2.INTER_AREA)
        region = cv2.resize(region, tam_proc, interpolation=cv2.INTER_NEAREST)

    if not np.any(region) or np.all(region):
        return None, 0.0, tam_proc

    # Solo trabajamos con la "silueta" esperada del avión:
    #Formas que sean muy distintas, no las consideramos
    silueta = region
    if proporciones is not None:
        geo = geometria(region)
        if geo is None:
            return None, 0.0, tam_proc
        silueta = ventana(region, geo, proporciones)
        if silueta is None:
            return None, 0.0, tam_proc

    # Esto era para una función que se llamaba grabcut
    # Ya no se usa porque es demasiado costoso para el computador
    ms_grabcut = 0.0

    # Centro y contornos
    contornos, _ = cv2.findContours(
        silueta, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contornos:
        return None, ms_grabcut, tam_proc

    contorno = max(contornos, key=cv2.contourArea)
    centro_proc = centroide(contorno)

    # Conversión para tener coordenadas de la cámara
    factor_xy = np.array([
        ancho_original / ancho_proc,
        alto_original / alto_proc,
    ])
    contorno = np.rint(contorno * factor_xy).astype(np.int32) + desplazamiento
    centro = centro_proc * factor_xy + desplazamiento

    _, _, cw, ch = cv2.boundingRect(contorno)

    return {
        "contorno": contorno,
        "centro": (float(centro[0]), float(centro[1])),
        "tam": (cw, ch),
    }, ms_grabcut, tam_proc

class Suavizador:
    # Se aplica un filtro exponencial
    def __init__(self,alfa):
        self.alfa = alfa
        self.value = None

    def actualizar(self, medido):
        medido = np.asarray(medido, dtype=np.float64)
        if self.value is None:
            self.value = medido
        else:
            self.value = self.alfa * medido + (1-self.alfa)*self.value
        return self.value

    def reiniciar(self):
        self.value = None

def error(cx, cy, frame):
    #Mide el error con respecto al centro de la imagen
    #Puede ser útil para el movimiento de los motores
    alto, ancho = frame.shape[:2]
    errorx = (cx-ancho/2)/(ancho/2)
    errory=(cy-alto/2)/(alto/2)
    return errorx,errory

#Dibuja contornos, puntos y rectángulos
def dibujo(vista,contorno,medicion):
    cx, cy, l, h = medicion

    p1 = (int(round(cx-l/2)), int(round(cy-h/2)))
    p2 = (int(round(cx+h/2)), int(round(cy+h/2)))

    #Dibuja el contorno del objeto que detecta
    #Esto es opcional, podríamos quedarnos solo con el bounding box
    #cv2.drawContours(vista, [contorno], -1, (0, 255, 0), 2)
    cv2.rectangle(vista, p1, p2, (0, 0, 255), 2)

    alto, ancho = vista.shape[:2]
    centro_img = (ancho // 2, alto // 2)
    objetivo = (int(round(cx)), int(round(cy)))
    #Yo pongo este círculo para recalcar cuál es el centro que calcula el código
    #También es opcional, por ahora nos quedamos con esto y la bounding box
    cv2.drawMarker(vista, centro_img, (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    #Línea para seguir el objeto (opcional)
    #cv2.line(vista, centro_img, objetivo, (255, 200, 0), 1)
    cv2.circle(vista, objetivo, 5, (255, 0, 0), -1)

def main():
    #Inicializacion de la camara
    print("Iniciando cámara.....")
    #Datos del color del avión junto con sus proporciones
    color, proporciones = COLOR_ROJO, None
    camara = cv2.VideoCapture(0)

    #Esto es para habilitar o deshabilitar la máscara
    ver_mascara = VISUALIZAR_MASCARAS
    seguidor = Seguidor()
    #"Filtro" suavizador del contorno
    filtro = Suavizador(ALFA_SUAVIZADO)

    try:
        if not camara.isOpened():
            print("Cámara no inicializó!")
            return
        print("Cámara inicio! Con e sales de las vistas, con m muestras máscaras y con r terminas el seguimiento")

        intervalo_0 = time.perf_counter()
        cuadros_intervalo = 0
        fps_texto = "--"

        while True:
            video, frame = camara.read() #Datos de lectura de la cámara
            if not video:
                print("La cámara falló y ya no entrega imagen:(")
                return
            #Copia sin ningún dibujo superpuesto
            copia = frame.copy()
            seguimiento_0 = time.perf_counter()

            mascara = red_mask(frame, color) #Máscara para el color rojo
            candidato = seguidor.find_best_target(mascara) #Búsqueda de candidato

            resultado = None
            ms_grabcut = 0.0

            #aseguramos que el candidato no sea un nulo
            if candidato is not None:
                resultado, ms_grabcut, _ = analizar_objetivo(frame, mascara, candidato, proporciones)
            segm_ms = (time.perf_counter()-seguimiento_0)*1000 #Tiempo de segmentación

            texto_error = "Objetivo --"
            if resultado is not None:
                #Asignación de los parámetros 
                seguidor.confirmacion(resultado["centro"], resultado["tam"])
                #centroides y tamaños
                cx, cy = resultado["centro"]
                l, h = resultado["tam"]

                medicion = filtro.actualizar([cx,cy,l,h])#Realizamos el suavizado a partir de los tamaños
                #y ahora dibujamos lo necesario para resaltar el avion
                dibujo(frame, resultado["contorno"], medicion)

                #Se calcula el error normalizado
                errorx, errory = error(medicion[0], medicion[1], frame)
                texto_error = (f"Error: ex={errorx:+.2f} ey={errory:+.2f} | "
                                               f"ancho={medicion[2]:.0f}px")
                                # Aquí se envían los errores a la torreta 
            else:
                seguidor.perder_seguimiento()
                if seguidor.perdidos> PERDIDOS_REINICIAR_SUAVIZADO:
                    filtro.reiniciar()

            #Temporización para dar información de los fps
            cuadros_intervalo += 1
            tiempo_actual = time.perf_counter()
            intervalo_tiempo = tiempo_actual - intervalo_0

            if intervalo_tiempo >= 1.0:
                fps_text = f"{cuadros_intervalo/intervalo_tiempo:.1f}"
                intervalo_0 = tiempo_actual
                cuadros_intervalo = 0

            #OPCIONAL: Poner parámetros útiles para ver qué tan óptimo es el código en vivo :3 
            ##texto = f"FPS: {fps_texto} | Segmentacion: {segm_ms:.0f} ms"
            ##cv2.putText(frame, texto, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
            #            0.6, (0, 255, 255), 2)
            ##cv2.putText(frame, texto_error, (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
            #            0.6, (0, 255, 255), 2)

            cv2.imshow("Camara", frame)

            if ver_mascara:
                final_mascara = np.zeros_like(mascara)
                if resultado is not None:
                    cv2.drawContours(final_mascara, resultado["contorno"],-1,255,cv2.FILLED)
                cv2.imshow("Región roja", mascara)
                cv2.imshow("Segmentación", final_mascara)

            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord("e"):
                break
            elif tecla == ord("m"):
                ver_mascara = not ver_mascara
                if not ver_mascara:
                    cv2.destroyWindow("Región roja")
                    cv2.destroyWindow("Segmentación")
            elif tecla == ord("r"):
                seguidor.reiniciar()
                seguidor.perder_seguimiento()
    finally:
        camara.release()
        cv2.destroyAllWindows()

if __name__=="__main__":
    main()

        
