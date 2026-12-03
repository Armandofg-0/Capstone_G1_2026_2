/*M///////////////////////////////////////////////////////////////////////////////////////
//
//                           License Agreement
//                For Open Source Computer Vision Library
//
// Copyright (C) 2010-2013, University of Nizhny Novgorod, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistribution's of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistribution's in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of the copyright holders may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.
//
//M*/

//
// Este modulo calcula el x del KCF: los numeros que describen el parche.

#pragma once

#include <opencv2/core.hpp>

// Extrae el FHOG del parche: 31 canales por celda.
//
// La imagen de entrada ("image") debe ser de 8 bits, con 1 o 3 canales, y conviene que
// sus dos dimensiones sean multiplos de cellSize. El parametro cellSize es el lado de la
// celda en pixeles (4 en el KCF). En "cells" se devuelve el tamano de la grilla, medido
// en celdas; ojo, es dos celdas menor que image / cellSize por lado, porque el Paso 4
// descarta el contorno (en el KCF: parche de 104 x 104 px, 26 x 26 celdas, quedan
// 24 x 24).
//
// Devuelve una matriz CV_32F con una fila por canal y una columna por celda (las celdas
// ordenadas por filas), es decir, de 31 x (cells.width * cells.height). En el KCF eso son
// 31 x 576 = 17856 numeros: el vector x. Se organiza asi para que quien la use pueda
// calcular una FFT 2D por canal simplemente reinterpretando una fila como una imagen.
cv::Mat extractHOG(const cv::Mat &image, int cellSize, cv::Size &cells);
