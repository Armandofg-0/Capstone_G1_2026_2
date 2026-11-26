// Implementacion del HOG de Felzenszwalb
//
// Los cinco pasos (seccion "Parentesis: que numeros van en x") se
// reparten en tres funciones:
//  - getFeatureMaps: Pasos 1 a 3. Gradiente de cada pixel, su bin de direccion y el
//    histograma por celda. Quedan 27 canales por celda.
//  - normalizeAndTruncate: Paso 4. Cuatro normalizaciones por celda, una por bloque de
//    2x2, y recorte en 0.2. Quedan 108 canales por celda.
//  - pcaFeatureMaps: Paso 5. La tabla de 4 bloques x 27 bins se suma por columnas y por
//    filas. Quedan 31 canales por celda.
//
// El codigo conserva el estilo de C del original (malloc, free y punteros "crudos"), que
// es el de la libreria de la que se tomo.

#include "fhog.hpp"

#include <opencv2/imgproc.hpp>
#include <cfloat>
#include <cmath>
#include <cstdlib>

// Todo lo de este namespace sin nombre solo es visible dentro de este archivo.
namespace {

// Bins insensibles al contraste (Paso 2): 9 direcciones en media vuelta, una cada 20
// grados. Los 18 bins sensibles son estas 9 y sus opuestas (sumandoles 9).
const int NUM_SECTOR = 9;

// Recorte del Paso 4: despues de normalizar, ningun valor puede superar 0.2, para que un
// borde muy marcado no aplaste al resto.
const float TRUNCATE_ALFA = 0.2f;

// Mapa rectangular de sizeX x sizeY celdas, donde cada celda guarda un vector de
// `numFeatures` componentes. El componente k de la celda (x, y) esta en
// map[(y * sizeX + x) * numFeatures + k], es decir, las celdas van por filas y, dentro de
// cada celda, sus componentes van seguidos.
struct FeatureMap
{
    int sizeX;
    int sizeY;
    int numFeatures;
    float *map;
};
//---------------------------------------------------------------------------
// Reserva un FeatureMap con todos sus valores en cero (calloc, a diferencia de malloc,
// deja la memoria reservada llena de ceros).
FeatureMap *allocFeatureMap(int sizeX, int sizeY, int numFeatures)
{
    FeatureMap *obj = new FeatureMap;
    obj->sizeX = sizeX;
    obj->sizeY = sizeY;
    obj->numFeatures = numFeatures;
    obj->map = (float *)calloc((size_t)sizeX * sizeY * numFeatures, sizeof(float));
    return obj;
}
//---------------------------------------------------------------------------
// Libera un FeatureMap (primero sus datos y luego la estructura).
void freeFeatureMap(FeatureMap *obj)
{
    free(obj->map);
    delete obj;
}
//---------------------------------------------------------------------------
// Pasos 1 a 3: del brillo a los bordes, de la direccion a un bin, y el histograma por
// celda. Salen 27 canales por celda: primero los 9 insensibles al contraste (canales 0 a
// 8) y despues los 18 sensibles (canales 9 a 26).
//
// k es el lado de la celda en pixeles.
FeatureMap *getFeatureMaps(const cv::Mat &image, const int k)
{
    const int height = image.rows;
    const int width = image.cols;
    const int numChannels = image.channels();

    // --- Paso 1: del brillo a los bordes ---
    // g_x = I[derecha] - I[izquierda] y g_y = I[abajo] - I[arriba], como en el .tex.
    // filter2D correlaciona (no da vuelta el kernel), asi que el kernel (-1, 0, 1) con el
    // ancla centrada da exactamente esas restas. Una constante sumada a toda la imagen se
    // cancela aqui: es la mitad "brillo" del requisito 1.
    const float kernel[3] = {-1.f, 0.f, 1.f};
    const cv::Mat kernel_dx(1, 3, CV_32F, (void *)kernel);
    const cv::Mat kernel_dy(3, 1, CV_32F, (void *)kernel);

    cv::Mat dx, dy; // Tipo Mat (matrices densas)
    // Funcion para convolucion con matrices:
    cv::filter2D(image, dx, CV_32F, kernel_dx);
    cv::filter2D(image, dy, CV_32F, kernel_dy);

    const int sizeX = width / k;         // celdas a lo ancho
    const int sizeY = height / k;        // celdas a lo alto
    const int p = 3 * NUM_SECTOR;        // 27 canales por celda
    const int stringSize = sizeX * p;    // cantidad de numeros en una fila completa de celdas

    FeatureMap *map = allocFeatureMap(sizeX, sizeY, p);

    // Direcciones de referencia del Paso 2: boundary_x[i], boundary_y[i] es el vector
    // unitario a i * 20 grados (las azules, 0 a 8, de la figura de los sectores del .tex).
    // Las naranjas (9 a 17) no se guardan: son estas mismas con el signo cambiado.
    float boundary_x[NUM_SECTOR + 1];
    float boundary_y[NUM_SECTOR + 1];
    for (int i = 0; i <= NUM_SECTOR; i++)
    {
        // Vectores unitarios de los bordes del sector repartidos en el semicirculo:
        const float arg = (float)i * ((float)CV_PI / (float)NUM_SECTOR);
        boundary_x[i] = cosf(arg);
        boundary_y[i] = sinf(arg);
    }

    // r: magnitud del gradiente de cada pixel ("cuanto borde hay", se usa como peso del
    // voto). alfa: sus dos bins, el insensible (0 a 8) y el sensible (0 a 17).
    float *r = (float *)malloc(sizeof(float) * (width * height));
    int *alfa = (int *)malloc(sizeof(int) * (width * height * 2));

    // Se recorren todos los pixeles menos el borde (ahi el gradiente no esta bien definido).
    for (int j = 1; j < height - 1; j++)
    {
        const float *datadx = dx.ptr<float>(j);
        const float *datady = dy.ptr<float>(j);
        for (int i = 1; i < width - 1; i++)
        {
            // En color, cada pixel tiene un gradiente por canal R, G y B; se queda con el
            // de mayor magnitud (donde el borde es mas marcado).
            float x = datadx[i * numChannels];
            float y = datady[i * numChannels];
            r[j * width + i] = sqrtf(x * x + y * y);

            for (int ch = 1; ch < numChannels; ch++)
            {
                const float tx = datadx[i * numChannels + ch];
                const float ty = datady[i * numChannels + ch];
                const float magnitude = sqrtf(tx * tx + ty * ty);
                if (magnitude > r[j * width + i])
                {
                    r[j * width + i] = magnitude;
                    x = tx;
                    y = ty;
                }
            }

            // --- Paso 2: de la direccion a un bin ---
            // La direccion de referencia mas cercana es la de mayor producto punto con el
            // gradiente (no hace falta calcular el angulo con atan2). Un producto muy
            // negativo significa que el gradiente apunta a la opuesta, la naranja kk + 9.
            // Asi, con 9 vectores se recorren las 18 direcciones.
            float maxDot = boundary_x[0] * x + boundary_y[0] * y;
            int maxi = 0;
            for (int kk = 0; kk < NUM_SECTOR; kk++)
            {
                const float dotProd = boundary_x[kk] * x + boundary_y[kk] * y;
                if (dotProd > maxDot)
                {
                    maxDot = dotProd;
                    maxi = kk;
                }
                else if (-dotProd > maxDot)
                {
                    maxDot = -dotProd;
                    maxi = kk + NUM_SECTOR;
                }
            }
            // El insensible "dobla" el circulo: a las naranjas les resta 9 (ej. 11 -> 2).
            alfa[j * width * 2 + i * 2] = maxi % NUM_SECTOR; // insensible (0..8)
            alfa[j * width * 2 + i * 2 + 1] = maxi;          // sensible (0..17)
        }
    }

    // --- Paso 3: el histograma por celda ---
    // Cada pixel vota con su magnitud r en los bins de su celda. Para que un pixel en el
    // limite entre celdas no salte de una a otra cuando el objeto se corre un pixel, el
    // voto se reparte entre las cuatro celdas mas cercanas (interpolacion bilineal): la
    // propia, la vecina en y, la vecina en x y la diagonal. Primero, los pesos 1D.
    //
    // nearest[ii] dice hacia que lado esta la celda vecina mas cercana para un pixel en
    // la posicion ii dentro de su celda: -1 (la anterior) si esta en la primera mitad, y
    // +1 (la siguiente) si esta en la segunda mitad.
    int *nearest = (int *)malloc(sizeof(int) * k);
    float *w = (float *)malloc(sizeof(float) * (k * 2));

    for (int i = 0; i < k / 2; i++)
        nearest[i] = -1;
    for (int i = k / 2; i < k; i++)
        nearest[i] = 1;

    // w[2j] es el peso para la celda propia y w[2j+1] el peso para la vecina, para un
    // pixel en la posicion j. a_x y b_x son las distancias del pixel al centro de la celda
    // propia y al de la vecina. La formula (1/a) * (a b / (a + b)) se simplifica a
    // b / (a + b): cuanto mas cerca esta de un centro, mas peso le da a esa celda, y los
    // dos pesos siempre suman 1.
    for (int j = 0; j < k / 2; j++)
    {
        const float b_x = k / 2 + j + 0.5f;
        const float a_x = k / 2 - j - 0.5f;
        w[j * 2] = 1.0f / a_x * ((a_x * b_x) / (a_x + b_x));
        w[j * 2 + 1] = 1.0f / b_x * ((a_x * b_x) / (a_x + b_x));
    }
    for (int j = k / 2; j < k; j++)
    {
        const float a_x = j - k / 2 + 0.5f;
        const float b_x = -j + k / 2 - 0.5f + k;
        w[j * 2] = 1.0f / a_x * ((a_x * b_x) / (a_x + b_x));
        w[j * 2 + 1] = 1.0f / b_x * ((a_x * b_x) / (a_x + b_x));
    }

    // Votacion. Se recorre cada celda (i, j) y cada pixel (ii, jj) dentro de ella. El
    // pixel vota en ambas versiones de su direccion: el bin insensible (a0, canales 0 a
    // 8) y el sensible (a1, canales 9 a 26), 9 + 18 = 27. El peso 2D de cada una de las
    // cuatro celdas es el producto de los pesos 1D en y (ii) y en x (jj). El histograma
    // resultante dice cuanto borde hay en cada direccion, pero no en que pixel estaba: esa
    // perdida es la tolerancia a deformaciones del requisito 2.
    for (int i = 0; i < sizeY; i++)
    {
        for (int j = 0; j < sizeX; j++)
        {
            for (int ii = 0; ii < k; ii++)
            {
                for (int jj = 0; jj < k; jj++)
                {
                    // Los pixeles del borde de la imagen no tienen gradiente: se saltan.
                    if (!(i * k + ii > 0 && i * k + ii < height - 1 &&
                          j * k + jj > 0 && j * k + jj < width - 1))
                        continue;

                    const int d = (k * i + ii) * width + (j * k + jj); // indice del pixel
                    const int a0 = alfa[d * 2];
                    const int a1 = alfa[d * 2 + 1] + NUM_SECTOR;
                    const int ni = i + nearest[ii]; // fila de la celda vecina
                    const int nj = j + nearest[jj]; // columna de la celda vecina

                    // Voto en la celda propia:
                    map->map[i * stringSize + j * p + a0] += r[d] * w[ii * 2] * w[jj * 2];
                    map->map[i * stringSize + j * p + a1] += r[d] * w[ii * 2] * w[jj * 2];

                    // Voto en la vecina de arriba o de abajo (si existe):
                    if (ni >= 0 && ni <= sizeY - 1)
                    {
                        map->map[ni * stringSize + j * p + a0] += r[d] * w[ii * 2 + 1] * w[jj * 2];
                        map->map[ni * stringSize + j * p + a1] += r[d] * w[ii * 2 + 1] * w[jj * 2];
                    }
                    // Voto en la vecina de la izquierda o de la derecha (si existe):
                    if (nj >= 0 && nj <= sizeX - 1)
                    {
                        map->map[i * stringSize + nj * p + a0] += r[d] * w[ii * 2] * w[jj * 2 + 1];
                        map->map[i * stringSize + nj * p + a1] += r[d] * w[ii * 2] * w[jj * 2 + 1];
                    }
                    // Voto en la vecina en diagonal (si existe):
                    if (ni >= 0 && ni <= sizeY - 1 && nj >= 0 && nj <= sizeX - 1)
                    {
                        map->map[ni * stringSize + nj * p + a0] += r[d] * w[ii * 2 + 1] * w[jj * 2 + 1];
                        map->map[ni * stringSize + nj * p + a1] += r[d] * w[ii * 2 + 1] * w[jj * 2 + 1];
                    }
                }
            }
        }
    }

    free(w);
    free(nearest);
    free(r);
    free(alfa);

    return map;
}
//---------------------------------------------------------------------------
// Paso 4: normalizacion por bloques. Es la otra mitad del requisito 1, el contraste: si
// la escena duplica su contraste, el histograma se duplica, y dividiendo por la energia
// de bordes de un bloque de 2x2 celdas (que tambien se duplica) el efecto se cancela.
//
// Cada celda pertenece a cuatro bloques (figura de los cuatro bloques en el .tex) y no
// hay razon para preferir uno, asi que se normaliza cuatro veces y se guardan las cuatro
// versiones: 4 x 27 = 108 canales. Las celdas del contorno no tienen sus cuatro bloques y
// se descartan: la grilla se achica en 2 por lado (26 x 26 -> 24 x 24 en el KCF).
//
// Detalle que el .tex no desarrolla: la energia de una celda se mide solo con sus 9 bins
// insensibles, no con los 27. Los sensibles son los mismos votos repartidos en mas bins,
// asi que no agregan informacion sobre "cuanto borde hay".
//
// Orden de los 108 canales de salida de una celda, que el Paso 5 necesita conocer:
//   [  0,  36): parte insensible, 4 bloques x 9 bins  (bloque b en 9 b + bin)
//   [ 36, 108): parte sensible,   4 bloques x 18 bins (bloque b en 36 + 18 b + bin)
void normalizeAndTruncate(FeatureMap *map, const float alfa)
{
    int sizeX = map->sizeX;
    int sizeY = map->sizeY;

    const int p = NUM_SECTOR;          // 9 canales sin signo
    const int xp = NUM_SECTOR * 3;     // 27 canales de entrada por celda
    const int pp = NUM_SECTOR * 12;    // 108 canales de salida por celda

    // Energia de cada celda: suma de los cuadrados de sus 9 bins insensibles. La energia
    // de un bloque sera la suma de las de sus 4 celdas.
    float *partOfNorm = (float *)malloc(sizeof(float) * (sizeX * sizeY));
    for (int i = 0; i < sizeX * sizeY; i++)
    {
        float valOfNorm = 0.0f;
        const int pos = i * map->numFeatures;
        for (int j = 0; j < p; j++)
            valOfNorm += map->map[pos + j] * map->map[pos + j];
        partOfNorm[i] = valOfNorm;
    }

    // El mapa de salida no tiene la primera ni la ultima fila y columna de celdas.
    sizeX -= 2;
    sizeY -= 2;

    float *newData = (float *)malloc(sizeof(float) * (sizeX * sizeY * pp));

    for (int i = 1; i <= sizeY; i++)
    {
        for (int j = 1; j <= sizeX; j++)
        {
            // pos1: celda (i, j) en el mapa de entrada (que tiene 2 celdas mas de ancho).
            // pos2: la misma celda en el mapa de salida (corrida en 1 por el borde quitado).
            const int pos1 = i * (sizeX + 2) * xp + j * xp;
            const int pos2 = (i - 1) * sizeX * pp + (j - 1) * pp;

            // Los cuatro bloques de 2x2 a los que pertenece esta celda: SE, NE, SW, NW
            // (sureste, noreste, suroeste y noroeste). dy y dx dicen hacia donde esta la
            // vecina de cada bloque. offLow y offHigh dicen donde se guarda, en la salida,
            // la parte sin signo (9 canales) y la parte con signo (18 canales) normalizada
            // con cada bloque.
            const int dy[4] = {+1, -1, +1, -1};
            const int dx[4] = {+1, +1, -1, -1};
            const int offLow[4] = {0, p, p * 2, p * 3};      // parte insensible al contraste
            const int offHigh[4] = {p * 4, p * 6, p * 8, p * 10}; // parte sensible al contraste

            for (int b = 0; b < 4; b++)
            {
                // Norma del bloque b: raiz de la energia de sus 4 celdas. Se divide por la
                // raiz porque el histograma escala lineal con el contraste y la energia,
                // cuadratico. FLT_EPSILON (un numero diminuto) evita dividir por cero en
                // zonas completamente lisas.
                const float valOfNorm = sqrtf(
                    partOfNorm[(i) * (sizeX + 2) + (j)] +
                    partOfNorm[(i) * (sizeX + 2) + (j + dx[b])] +
                    partOfNorm[(i + dy[b]) * (sizeX + 2) + (j)] +
                    partOfNorm[(i + dy[b]) * (sizeX + 2) + (j + dx[b])]) + FLT_EPSILON;

                for (int ii = 0; ii < p; ii++)
                    newData[pos2 + offLow[b] + ii] = map->map[pos1 + ii] / valOfNorm;
                for (int ii = 0; ii < 2 * p; ii++)
                    newData[pos2 + offHigh[b] + ii] = map->map[pos1 + p + ii] / valOfNorm;
            }
        }
    }

    // Recorte: ningun valor puede superar alfa (0.2). Va despues de normalizar, de modo
    // que el limite es relativo a la energia del vecindario.
    for (int i = 0; i < sizeX * sizeY * pp; i++)
        if (newData[i] > alfa)
            newData[i] = alfa;

    map->numFeatures = pp;
    map->sizeX = sizeX;
    map->sizeY = sizeY;

    free(map->map);
    free(partOfNorm);
    map->map = newData;
}
//---------------------------------------------------------------------------
// Paso 5: de 108 a 31 canales. Los 108 valores se ven como una tabla de 4 filas (los
// bloques) por 27 columnas (los bins), que se comprime sumando en las dos direcciones:
//  - sumando cada columna: 27 canales de orientacion, "hacia donde" apuntan los bordes
//    (primero los 18 sensibles y despues los 9 insensibles);
//  - sumando cada fila, solo sobre los 18 sensibles: 4 canales de textura, "cuanta"
//    estructura hay respecto de cada vecindario.
// El nombre "pca" viene del articulo de Felzenszwalb, que encontro esta proyeccion con un
// PCA y la reemplazo por estas sumas; aqui no se calcula ningun PCA.
//
// Detalle que el .tex no desarrolla: cada suma se escala para que los dos grupos queden
// comparables. Las de orientacion juntan 4 valores y se multiplican por ny = 1/sqrt(4);
// las de textura juntan 18 y se multiplican por nx = 1/sqrt(18). De ahi los maximos que
// cita el .tex: 4 x 0.2 / 2 = 0.4 en orientacion y 18 x 0.2 / sqrt(18) = 0.85 en textura.
void pcaFeatureMaps(FeatureMap *map)
{
    const int sizeX = map->sizeX;
    const int sizeY = map->sizeY;
    const int p = map->numFeatures;        // 108 canales de entrada
    const int pp = NUM_SECTOR * 3 + 4;     // 31 canales de salida
    const int yp = 4;                      // bloques de normalizacion
    const int xp = NUM_SECTOR;             // 9 orientaciones

    const float nx = 1.0f / sqrtf((float)(xp * 2));
    const float ny = 1.0f / sqrtf((float)(yp));

    float *newData = (float *)malloc(sizeof(float) * (sizeX * sizeY * pp));

    for (int i = 0; i < sizeY; i++)
    {
        for (int j = 0; j < sizeX; j++)
        {
            const int pos1 = (i * sizeX + j) * p;   // celda en la entrada
            const int pos2 = (i * sizeX + j) * pp;  // celda en la salida
            int k = 0;                              // proximo canal de salida a escribir

            // Orden de la entrada (ver normalizeAndTruncate): los primeros 36 canales
            // (4 bloques x 9) son la parte insensible, y desde el canal 36 (yp * xp)
            // vienen los 72 de la parte sensible (4 bloques x 18).

            // Orientacion, 18 sensibles: cada columna sumada sobre los 4 bloques.
            for (int jj = 0; jj < xp * 2; jj++)
            {
                float val = 0;
                for (int ii = 0; ii < yp; ii++)
                    val += map->map[pos1 + yp * xp + ii * xp * 2 + jj];
                newData[pos2 + k++] = val * ny;
            }
            // Orientacion, 9 insensibles: cada columna sumada sobre los 4 bloques.
            for (int jj = 0; jj < xp; jj++)
            {
                float val = 0;
                for (int ii = 0; ii < yp; ii++)
                    val += map->map[pos1 + ii * xp + jj];
                newData[pos2 + k++] = val * ny;
            }
            // Textura: cada fila (bloque) sumada sobre sus 18 bins sensibles.
            for (int ii = 0; ii < yp; ii++)
            {
                float val = 0;
                for (int jj = 0; jj < 2 * xp; jj++)
                    val += map->map[pos1 + yp * xp + ii * xp * 2 + jj];
                newData[pos2 + k++] = val * nx;
            }
        }
    }

    map->numFeatures = pp;
    free(map->map);
    map->map = newData;
}

} // namespace

// Funcion publica: aplica los cinco pasos y devuelve x en el formato que necesita el
// KCF (una fila por canal).
cv::Mat extractHOG(const cv::Mat &image, int cellSize, cv::Size &cells)
{
    FeatureMap *map = getFeatureMaps(image, cellSize);
    normalizeAndTruncate(map, TRUNCATE_ALFA);
    pcaFeatureMaps(map);

    cells = cv::Size(map->sizeX, map->sizeY);

    // map->map esta organizado como (celdas x canales); se transpone a (canales x
    // celdas) para que cada fila sea un canal de caracteristica. Primero se "envuelve"
    // la memoria en una cv::Mat sin copiarla, y t() (transponer) si hace una copia
    // completa, asi que el mapa se puede liberar justo despues.
    const cv::Mat wrapped(map->sizeX * map->sizeY, map->numFeatures, CV_32F, map->map);
    cv::Mat features = wrapped.t();

    freeFeatureMap(map);
    return features;
}
