<a id="inicio"></a>

# Matrices de Transformación

> Las matrices de transformación permiten describir de forma compacta cómo se relacionan puntos, vectores y sistemas de referencia. Esta hoja parte de las transformaciones lineales de 2D y 3D, explica por qué la traslación exige coordenadas homogéneas y llega hasta las representaciones de orientación y pose utilizadas en robótica, visión por computador y ROS 2 TF2.

---

## 📌 Ficha rápida

| Campo | Información |
|---|---|
| Disciplina | Métodos Matemáticos / Geometría para robótica |
| Tema | Matrices de Transformación |
| Nivel | Básico → Intermedio → Avanzado |
| Requisitos | Vectores, matrices, trigonometría y multiplicación matricial |
| Herramientas previstas | NumPy, Matplotlib, OpenCV, ROS 2 Iron y TF2 |
| Lenguajes previstos | Python para demos matemáticas; C++ para ROS 2 / TF2 |
| Aplicaciones | Cambio de sistema de referencia, pose, sensores, visión 3D, navegación y SLAM |
| Proyecto relacionado | Robótica móvil, percepción y geometría 3D |

---

## 🧭 Antes de leer esta página

Conviene manejar previamente:

- suma y producto de vectores;
- producto matriz-vector y matriz-matriz;
- seno y coseno;
- noción de sistema de coordenadas cartesiano;
- conceptos básicos de programación en Python para las futuras demostraciones.

No es necesario conocer previamente cuaterniones, grupos de Lie ni ROS 2 TF2: se introducen desde la intuición necesaria para esta hoja.

---

<a id="convenciones"></a>

## 📐 Convenciones utilizadas en toda la hoja

Para evitar uno de los errores más comunes en geometría y robótica, se fijan desde el principio las siguientes convenciones:

- Se usan **vectores columna**.
- Los sistemas 3D son **dextrógiros** (regla de la mano derecha).
- Una matriz de rotación activa elemental usa la convención habitual de ángulo positivo antihorario en 2D.
- La notación ${}^{A}R_{B}$ describe la orientación del frame `{B}` expresada respecto a `{A}`.
- La notación ${}^{A}T_{B}$ describe la pose de `{B}` respecto a `{A}` y transforma coordenadas expresadas en `{B}` a coordenadas expresadas en `{A}`.
- La composición sigue la regla de cancelación de frames:

```math
{}^{A}T_{C}
=
{}^{A}T_{B}\;{}^{B}T_{C}
```

- Los ángulos se indicarán en grados en ejemplos intuitivos y en radianes cuando se conecten con código o cálculo diferencial.

> **Idea clave:** una misma matriz puede aparecer en contextos de rotación activa o de cambio de coordenadas. La matriz no cambia; cambia la pregunta que estamos respondiendo. Por eso siempre se debe especificar qué representa cada frame y en qué frame están expresadas las coordenadas.

---

<a id="indice"></a>

## 📑 Índice general

1. [Fundamentos: matrices y transformaciones lineales](#1-fundamentos-matrices-y-transformaciones-lineales)
   - [1.1. Puntos, vectores y transformaciones geométricas](#1-1-puntos-vectores-y-transformaciones-geometricas)
   - [1.2. Producto matriz-vector](#1-2-producto-matriz-vector)
   - [1.3. Transformaciones lineales y principio de superposición](#1-3-transformaciones-lineales-y-principio-de-superposicion)
   - [1.4. Interpretación geométrica de una matriz y cambio de base](#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base)
   - [1.5. Mini resumen del apartado 1](#sec-1-mini-resumen)
2. [Transformaciones básicas en 2D](#2-transformaciones-basicas-en-2d)
   - [2.1. Traslación en 2D](#2-1-traslacion-en-2d)
   - [2.2. Rotación en 2D](#2-2-rotacion-en-2d)
   - [2.3. Escalado en 2D](#2-3-escalado-en-2d)
   - [2.4. Reflexión y cizallamiento](#2-4-reflexion-y-cizallamiento)
   - [2.5. Composición y orden de las transformaciones 2D](#2-5-composicion-y-orden-de-las-transformaciones-2d)
   - [2.6. Mini resumen del apartado 2](#sec-2-mini-resumen)
3. [Transformaciones básicas en 3D](#3-transformaciones-basicas-en-3d)
   - [3.1. Traslación en 3D](#3-1-traslacion-en-3d)
   - [3.2. Rotaciones elementales alrededor de X, Y y Z](#3-2-rotaciones-elementales-alrededor-de-x-y-z)
   - [3.3. Propiedades de una matriz de rotación 3D](#3-3-propiedades-de-una-matriz-de-rotacion-3d)
   - [3.4. Escalado en 3D](#3-4-escalado-en-3d)
   - [3.5. Composición de rotaciones: intrínsecas y extrínsecas](#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas)
   - [3.6. Mini resumen del apartado 3](#sec-3-mini-resumen)
4. [De las transformaciones afines a las coordenadas homogéneas](#4-de-las-transformaciones-afines-a-las-coordenadas-homogeneas)
   - [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal)
   - [4.2. Transformación afín: p' = Ap + t](#4-2-transformacion-afin-p-ap-t)
   - [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d)
   - [4.4. Coordenadas homogéneas en 3D](#4-4-coordenadas-homogeneas-en-3d)
   - [4.5. Puntos, direcciones y la coordenada w](#4-5-puntos-direcciones-y-la-coordenada-w)
   - [4.6. Normalización homogénea y puntos en el infinito](#4-6-normalizacion-homogenea-y-puntos-en-el-infinito)
   - [4.7. Mini resumen del apartado 4](#sec-4-mini-resumen)
5. [Matrices homogéneas, sistemas de referencia y pose](#5-matrices-homogeneas-sistemas-de-referencia-y-pose)
   - [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d)
   - [5.2. Qué es un sistema de referencia o frame](#5-2-que-es-un-sistema-de-referencia-o-frame)
   - [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames)
   - [5.4. Rotación activa frente a cambio pasivo de coordenadas](#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas)
   - [5.5. Pose: posición y orientación en una sola matriz](#5-5-pose-posicion-y-orientacion-en-una-sola-matriz)
   - [5.6. Cómo leer geométricamente una matriz homogénea](#5-6-como-leer-geometricamente-una-matriz-homogenea)
   - [5.7. Mini resumen del apartado 5](#sec-5-mini-resumen)
6. [Composición, inversión y cadenas de transformaciones](#6-composicion-inversion-y-cadenas-de-transformaciones)
   - [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas)
   - [6.2. El orden de multiplicación importa](#6-2-el-orden-de-multiplicacion-importa)
   - [6.3. Inversa de una transformación rígida](#6-3-inversa-de-una-transformacion-rigida)
   - [6.4. Transformación relativa entre dos frames](#6-4-transformacion-relativa-entre-dos-frames)
   - [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto)
   - [6.6. Ejemplo numérico completo con varios frames](#6-6-ejemplo-numerico-completo-con-varios-frames)
   - [6.7. Mini resumen del apartado 6](#sec-6-mini-resumen)
7. [Formas de representación de la orientación y la pose](#7-formas-de-representacion-de-la-orientacion-y-la-pose)
   - [7.1. Ángulos de Euler y roll-pitch-yaw](#7-1-angulos-de-euler-y-roll-pitch-yaw)
   - [7.2. Eje-ángulo y fórmula de Rodrigues](#7-2-eje-angulo-y-formula-de-rodrigues)
   - [7.3. Cuaterniones](#7-3-cuaterniones)
   - [7.4. El grupo SO(3)](#7-4-el-grupo-so3)
   - [7.5. El grupo SE(3)](#7-5-el-grupo-se3)
   - [7.6. Álgebras de Lie so(3) y se(3)](#7-6-algebras-de-lie-so3-y-se3)
   - [7.7. Mapas exponencial y logarítmico](#7-7-mapas-exponencial-y-logaritmico)
   - [7.8. Comparación y conversiones entre representaciones](#7-8-comparacion-y-conversiones-entre-representaciones)
   - [7.9. Mini resumen del apartado 7](#sec-7-mini-resumen)
8. [Familias de transformaciones geométricas](#8-familias-de-transformaciones-geometricas)
   - [8.1. Transformación euclídea o rígida](#8-1-transformacion-euclidea-o-rigida)
   - [8.2. Transformación de similitud](#8-2-transformacion-de-similitud)
   - [8.3. Transformación afín](#8-3-transformacion-afin)
   - [8.4. Transformación proyectiva y homografía](#8-4-transformacion-proyectiva-y-homografia)
   - [8.5. Grados de libertad e invariantes geométricos](#8-5-grados-de-libertad-e-invariantes-geometricos)
   - [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador)
   - [8.7. Mini resumen del apartado 8](#sec-8-mini-resumen)
9. [Matrices de transformación en robótica y ROS 2 TF2](#9-matrices-de-transformacion-en-robotica-y-ros-2-tf2)
   - [9.1. Por qué un robot necesita muchos frames](#9-1-por-que-un-robot-necesita-muchos-frames)
   - [9.2. Árbol de transformaciones de TF2](#9-2-arbol-de-transformaciones-de-tf2)
   - [9.3. Transformaciones estáticas](#9-3-transformaciones-estaticas)
   - [9.4. Transformaciones dinámicas y broadcaster](#9-4-transformaciones-dinamicas-y-broadcaster)
   - [9.5. Listener, buffer y lookup de transformaciones](#9-5-listener-buffer-y-lookup-de-transformaciones)
   - [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion)
   - [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto)
   - [9.8. Errores frecuentes y depuración de TF2](#9-8-errores-frecuentes-y-depuracion-de-tf2)
   - [9.9. Mini resumen del apartado 9](#sec-9-mini-resumen)
10. [Resumen, errores y conexiones](#10-resumen-errores-y-conexiones)
   - [10.1. Tabla resumen de matrices y representaciones](#10-1-tabla-resumen-de-matrices-y-representaciones)
   - [10.2. Errores conceptuales frecuentes](#10-2-errores-conceptuales-frecuentes)
   - [10.3. Procedimiento recomendado para resolver problemas de frames](#10-3-procedimiento-recomendado-para-resolver-problemas-de-frames)
   - [10.4. Conexiones con otras materias de robótica](#10-4-conexiones-con-otras-materias-de-robotica)
   - [10.5. Mini resumen del apartado y cierre final](#10-5-resumen-final)

---

## 🧠 Mapa general de la hoja

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 35, "rankSpacing": 55}, "theme": "base"}}%%
flowchart LR
    M["Matrices de Transformación"]
    A["1. Fundamentos"]
    B["2. Transformaciones 2D"]
    C["3. Transformaciones 3D"]
    D["4. Coordenadas homogéneas"]
    E["5. Frames y pose"]
    F["6. Composición e inversa"]
    G["7. Representaciones 3D"]
    H["8. Familias geométricas"]
    I["9. Robótica y TF2"]
    J["10. Resumen"]

    M --> A --> B --> C --> D --> E --> F --> G
    G --> H
    G --> I
    H --> J
    I --> J

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#1-fundamentos-matrices-y-transformaciones-lineales" "Ir al apartado 1"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-transformaciones-basicas-en-2d" "Ir al apartado 2"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-transformaciones-basicas-en-3d" "Ir al apartado 3"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-de-las-transformaciones-afines-a-las-coordenadas-homogeneas" "Ir al apartado 4"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-matrices-homogeneas-sistemas-de-referencia-y-pose" "Ir al apartado 5"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-composicion-inversion-y-cadenas-de-transformaciones" "Ir al apartado 6"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-formas-de-representacion-de-la-orientacion-y-la-pose" "Ir al apartado 7"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-familias-de-transformaciones-geometricas" "Ir al apartado 8"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-matrices-de-transformacion-en-robotica-y-ros-2-tf2" "Ir al apartado 9"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-resumen-errores-y-conexiones" "Ir al apartado 10"
```

---

<a id="1-fundamentos-matrices-y-transformaciones-lineales"></a>

# 1. Fundamentos: matrices y transformaciones lineales

Antes de utilizar una matriz para describir la pose de un robot hay que entender qué hace realmente el producto matriz-vector. Este apartado conserva la idea central de la versión original de la wiki: una matriz no es solo una tabla de números, sino una regla que transforma coordenadas y, geométricamente, modifica cómo se expresan o se mueven los vectores de un espacio.

## Bibliografía y enlaces de interés

- [MIT OpenCourseWare — Linear Transformations and their Matrices](https://ocw.mit.edu/courses/18-06sc-linear-algebra-fall-2011/pages/positive-definite-matrices-and-applications/linear-transformations-and-their-matrices/) — referencia para la interpretación de matrices como transformaciones lineales.
- [Modern Robotics — Rotation Matrices, Part 1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-1-of-2/) — introduce matrices de rotación, ortogonalidad y la interpretación de sus columnas.
- [Modern Robotics — Rotation Matrices, Part 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-2-of-2/) — distingue orientación, cambio de frame y rotación de vectores.

## 🧠 Mapa del apartado 1

```mermaid
flowchart LR
    A["1. Fundamentos"] --> B["1.1. Puntos y vectores"]
    A --> C["1.2. Producto matriz-vector"]
    A --> D["1.3. Linealidad"]
    A --> E["1.4. Columnas y cambio de base"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#1-1-puntos-vectores-y-transformaciones-geometricas" "Ir a 1.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#1-2-producto-matriz-vector" "Ir a 1.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#1-3-transformaciones-lineales-y-principio-de-superposicion" "Ir a 1.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base" "Ir a 1.4"
```

<a id="1-1-puntos-vectores-y-transformaciones-geometricas"></a>

## 1.1. Puntos, vectores y transformaciones geométricas

Un punto y un vector pueden compartir una representación numérica, pero no el mismo significado geométrico: sus coordenadas dependen del sistema de referencia y una dirección no debe comportarse como una posición ante una traslación.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["1.1. Puntos, vectores y transformaciones geométricas"]
    A --> N1["1.1.1. Punto, vector y coordenadas"]
    A --> N2["1.1.2. Qué significa transformar"]
    A --> N3["1.1.3. Puntos frente a direcciones"]
```


<a id="1-1-1-punto-vector-y-coordenadas"></a>

### 1.1.1. Punto, vector y coordenadas

Un **punto** representa una posición geométrica. Un **vector** representa una magnitud con dirección y sentido, por ejemplo un desplazamiento o una velocidad. Numéricamente pueden escribirse con las mismas componentes, pero su significado no es idéntico.

En 2D:

```math
p=
\begin{bmatrix}
x\\y
\end{bmatrix}
```

En 3D:

```math
P=
\begin{bmatrix}
X\\Y\\Z
\end{bmatrix}
```

Es importante recordar que las componentes no existen de forma aislada: son las coordenadas **respecto a un sistema de referencia**. El mismo punto físico puede tener valores distintos si se expresa desde otro origen o con otros ejes.

> **Idea clave:** las coordenadas son una descripción del objeto geométrico respecto a un frame; no son el objeto geométrico en sí.

![Resultado del apartado 1.1: puntos, vectores y sistemas de referencia](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/01_fundamentos/01_puntos_vectores_transformaciones.png)

> En la imagen se observa el mismo punto físico $P$ y el mismo vector $v$ junto a los frames {A} y {B}. El frame {B} aparece trasladado y rotado respecto a {A}, por lo que cambian las coordenadas con las que se describen los objetos aunque su geometría física permanezca fija.

<a id="1-1-2-que-significa-transformar"></a>

### 1.1.2. Qué significa transformar

Una transformación geométrica toma un objeto expresado mediante unas coordenadas y produce otras coordenadas. Según el problema, puede interpretarse como:

- mover realmente un punto o un cuerpo;
- cambiar la orientación de un vector;
- cambiar el sistema de referencia desde el que se expresa el mismo objeto;
- deformar una figura mediante escalado o cizalla;
- proyectar geometría 3D sobre un plano de imagen.

De forma abstracta escribimos:

```math
p_2=f(p_1)
```

La utilidad de las matrices aparece cuando la función $f$ puede representarse mediante productos matriciales. Esta forma es especialmente conveniente porque la composición de varias operaciones se convierte en multiplicación de matrices.

<a id="1-1-3-puntos-frente-a-direcciones"></a>

### 1.1.3. Puntos frente a direcciones

La diferencia entre punto y dirección será fundamental al introducir coordenadas homogéneas. Si movemos el origen de un sistema, la posición de un punto sí cambia, pero una dirección ideal no debe trasladarse.

Por ejemplo, el vector que representa “avanzar un metro en la dirección del eje $x$” sigue teniendo la misma dirección aunque el origen del mapa se mueva. Más adelante veremos que las coordenadas homogéneas codifican esta diferencia usando $w=1$ para puntos y $w=0$ para direcciones.

**Código del apartado:**

- [01_puntos_vectores_transformaciones.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/01_fundamentos/01_puntos_vectores_transformaciones.py) — El programa mantiene fijos un punto $P$ y un vector $v$ mientras introduce un segundo frame {B}. Primero hace coincidir {B} con {A}, después traslada su origen y finalmente rota sus ejes. En cada estado calcula las coordenadas del punto y las componentes del vector respecto a ambos frames, mostrando que trasladar el origen cambia las coordenadas de un punto, mientras que una dirección no depende de esa traslación; al rotar los ejes sí cambian las componentes con las que se describe el vector.

[01_puntos_vectores_transformaciones.webm](https://github.com/user-attachments/assets/e9b9258f-7858-4fd4-a2e4-3cc68daf8f0c)

> El vídeo muestra la animación completa: presentación de punto y vector, aparición del frame {B}, traslación de su origen y rotación de sus ejes. Durante todo el proceso $P$ y $v$ permanecen físicamente fijos y el panel numérico permite observar cómo cambia únicamente su descripción respecto al sistema de referencia.

<a id="1-1-4-ideas-importantes"></a>

### 1.1.4. Ideas importantes

- Un punto y un vector pueden compartir una representación numérica, pero no el mismo significado geométrico: sus coordenadas dependen del sistema de referencia y una dirección no debe comportarse como una posición ante una traslación.
- Para dominar el subapartado conviene relacionar entre sí **Punto, vector y coordenadas**, **Qué significa transformar**, **Puntos frente a direcciones**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="1-1-5-errores-comunes"></a>

### 1.1.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="1-1-6-mini-resumen"></a>

### 1.1.6. Mini resumen

Un punto y un vector pueden compartir una representación numérica, pero no el mismo significado geométrico: sus coordenadas dependen del sistema de referencia y una dirección no debe comportarse como una posición ante una traslación.

<a id="1-1-7-conexiones-otros-apartados"></a>

### 1.1.7. Conexiones con otros apartados

- [1.2. Producto matriz-vector](#1-2-producto-matriz-vector) — continúa la progresión conceptual a partir de este resultado.
- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="1-1-8-relaciones-disciplinas"></a>

### 1.1.8. Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — implementación numérica con NumPy y comprobaciones matriciales.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — puntos, vectores y cambios de base aparecen continuamente en geometría de cámara.

<a id="1-1-9-siguiente-lectura"></a>

### 1.1.9. Siguiente lectura recomendada

Continúa con [1.2. Producto matriz-vector](#1-2-producto-matriz-vector).

<a id="1-2-producto-matriz-vector"></a>

## 1.2. Producto matriz-vector

El producto matriz-vector puede interpretarse como una aplicación lineal y, a la vez, como una combinación lineal de las columnas de la matriz; ambas lecturas serán esenciales en rotaciones y cambios de base.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["1.2. Producto matriz-vector"]
    A --> N1["1.2.1. Cálculo fila por columna"]
    A --> N2["1.2.2. Ejemplo numérico"]
    A --> N3["1.2.3. La matriz como función"]
```


<a id="1-2-1-calculo-fila-por-columna"></a>

### 1.2.1. Cálculo fila por columna

Sea una matriz general 2D:

```math
A=
\begin{bmatrix}
a & b\\
c & d
\end{bmatrix}
```

y un vector:

```math
p_1=
\begin{bmatrix}
x_1\\y_1
\end{bmatrix}.
```

El producto

```math
p_2=Ap_1
```

produce:

```math
\begin{bmatrix}
x_2\\y_2
\end{bmatrix}
=
\begin{bmatrix}
a & b\\c & d
\end{bmatrix}
\begin{bmatrix}
x_1\\y_1
\end{bmatrix}
=
\begin{bmatrix}
ax_1+by_1\\cx_1+dy_1
\end{bmatrix}.
```

Cada componente de salida es una combinación lineal de las componentes de entrada.

<a id="1-2-2-ejemplo-numerico"></a>

### 1.2.2. Ejemplo numérico

Conservemos el ejemplo de la versión original:

```math
A=
\begin{bmatrix}
2 & -1\\
3 & 4
\end{bmatrix},
\qquad
p_1=
\begin{bmatrix}
5\\2
\end{bmatrix}.
```

Entonces:

```math
p_2
=
Ap_1
=
\begin{bmatrix}
2\cdot5-1\cdot2\\
3\cdot5+4\cdot2
\end{bmatrix}
=
\begin{bmatrix}
8\\23
\end{bmatrix}.
```

El cálculo numérico es sencillo, pero la pregunta más interesante es qué transformación geométrica representa $A$. Para responderla hay que observar qué hace la matriz sobre una base.

<a id="1-2-3-matriz-como-funcion"></a>

### 1.2.3. La matriz como función

Si mantenemos fija $A$, la expresión $p_2=Ap_1$ define una función que asigna un vector de salida a cada vector de entrada. La matriz es por tanto una representación algebraica de esa función.

**Código del apartado:**

- [02_producto_matriz_vector.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/01_fundamentos/02_producto_matriz_vector.py) — El programa utiliza el mismo ejemplo numérico de este subapartado, con $A=\begin{bmatrix}2&-1\\3&4\end{bmatrix}$ y $p=\begin{bmatrix}5\\2\end{bmatrix}$. Primero interpreta $Ap$ como la combinación lineal $x\,a_1+y\,a_2$ de las columnas de $A$ y construye visualmente las dos contribuciones hasta obtener $Ap=[8,23]^T$. Después aplica progresivamente la misma matriz a una cuadrícula completa para mostrar que $p\mapsto Ap$ es una regla que actúa sobre todos los vectores del plano.

![Resultado del apartado 1.2: producto matriz-vector](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/01_fundamentos/02_producto_matriz_vector.png)

> La imagen final muestra el plano ya transformado por $A$, junto con el vector original, su imagen $Ap$ y las columnas de la matriz. Permite relacionar el cálculo numérico del producto con la deformación geométrica producida sobre el espacio.

[02_producto_matriz_vector.webm](https://github.com/user-attachments/assets/f445a27f-730d-46bd-9883-94fb2901d2a3)

> El vídeo muestra primero cómo las componentes de $p$ escalan las columnas de $A$ y cómo su suma produce $Ap$. A continuación interpola desde la identidad hasta $A$, de forma que se observa continuamente cómo la matriz transforma la cuadrícula y el vector.

<a id="1-2-4-ideas-importantes"></a>

### 1.2.4. Ideas importantes

- El producto matriz-vector puede interpretarse como una aplicación lineal y, a la vez, como una combinación lineal de las columnas de la matriz; ambas lecturas serán esenciales en rotaciones y cambios de base.
- Para dominar el subapartado conviene relacionar entre sí **Cálculo fila por columna**, **Ejemplo numérico**, **La matriz como función**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="1-2-5-errores-comunes"></a>

### 1.2.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="1-2-6-mini-resumen"></a>

### 1.2.6. Mini resumen

El producto matriz-vector puede interpretarse como una aplicación lineal y, a la vez, como una combinación lineal de las columnas de la matriz; ambas lecturas serán esenciales en rotaciones y cambios de base.

<a id="1-2-7-conexiones-otros-apartados"></a>

### 1.2.7. Conexiones con otros apartados

- [1.1. Puntos, vectores y transformaciones geométricas](#1-1-puntos-vectores-y-transformaciones-geometricas) — aporta el contexto inmediatamente anterior para entender este concepto.
- [1.3. Transformaciones lineales y principio de superposición](#1-3-transformaciones-lineales-y-principio-de-superposicion) — continúa la progresión conceptual a partir de este resultado.
- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="1-2-8-relaciones-disciplinas"></a>

### 1.2.8. Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — implementación numérica con NumPy y comprobaciones matriciales.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — puntos, vectores y cambios de base aparecen continuamente en geometría de cámara.

<a id="1-2-9-siguiente-lectura"></a>

### 1.2.9. Siguiente lectura recomendada

Continúa con [1.3. Transformaciones lineales y principio de superposición](#1-3-transformaciones-lineales-y-principio-de-superposicion).

<a id="1-3-transformaciones-lineales-y-principio-de-superposicion"></a>

## 1.3. Transformaciones lineales y principio de superposición

La linealidad preserva combinaciones lineales y obliga a que el origen permanezca fijo, lo que permite distinguir con claridad las transformaciones lineales de las afines.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["1.3. Transformaciones lineales y principio de superposición"]
    A --> N1["1.3.1. Definición de linealidad"]
    A --> N2["1.3.2. Consecuencia fundamental: el origen permanece fijo"]
    A --> N3["1.3.3. Qué operaciones son lineales"]
```


<a id="1-3-1-definicion-linealidad"></a>

### 1.3.1. Definición de linealidad

Una transformación $f$ es lineal si preserva combinaciones lineales:

```math
f(\alpha p+\beta q)
=
\alpha f(p)+\beta f(q).
```

Esto equivale a cumplir simultáneamente aditividad y homogeneidad:

```math
f(p+q)=f(p)+f(q)
```

```math
f(\lambda p)=\lambda f(p).
```

Toda transformación de la forma $f(p)=Ap$ cumple estas propiedades.

<a id="1-3-2-el-origen-permanece-fijo"></a>

### 1.3.2. Consecuencia fundamental: el origen permanece fijo

Si $f(p)=Ap$, entonces:

```math
f(0)=A0=0.
```

Por tanto, una transformación lineal no puede desplazar el origen. Esta observación aparentemente sencilla explica por qué una traslación no puede representarse con una matriz $2\times2$ sobre coordenadas 2D ni con una matriz $3\times3$ sobre coordenadas 3D.

Esta limitación será el puente natural hacia las transformaciones afines y las coordenadas homogéneas.

<a id="1-3-3-que-operaciones-son-lineales"></a>

### 1.3.3. Qué operaciones son lineales

Respecto al origen, son ejemplos de transformaciones lineales:

- rotación;
- escalado;
- reflexión;
- cizallamiento;
- proyección lineal.

Una traslación no es lineal, porque mueve el origen. Una combinación de transformación lineal y traslación tiene la forma $Ap+t$ y se denomina **transformación afín**.

**Código del apartado:**

- [03_transformaciones_lineales_superposicion.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/01_fundamentos/03_transformaciones_lineales_superposicion.py) — El programa comprueba visualmente las dos propiedades de la linealidad. Para la aditividad compara $A(u+v)$ con $Au+Av$; para la homogeneidad compara $A(\lambda u)$ con $\lambda Au$. Después transforma una cuadrícula completa para mostrar que, aunque el plano se deforme, el origen siempre verifica $A0=0$. De esta forma se conectan el principio de superposición y la imposibilidad de representar una traslación pura mediante $p\mapsto Ap$.

![Resultado del apartado 1.3: linealidad y principio de superposición](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/01_fundamentos/03_transformaciones_lineales_superposicion.png)

> La imagen final reúne las ideas principales de la transformación lineal: la cuadrícula aparece deformada, la suma de vectores se conserva bajo la transformación y el origen permanece fijo. Esto permite distinguir visualmente una transformación lineal de una traslación.

[03_transformaciones_lineales_superposicion.webm](https://github.com/user-attachments/assets/1c68f528-f1ab-4814-9d87-92cdfe9120be)

> El vídeo muestra por etapas la aditividad, la homogeneidad y la deformación de la cuadrícula. En la última parte se destaca que el origen no se mueve durante toda la transformación, reforzando la propiedad $f(0)=0$.

<a id="1-3-4-ideas-importantes"></a>

### 1.3.4. Ideas importantes

- La linealidad preserva combinaciones lineales y obliga a que el origen permanezca fijo, lo que permite distinguir con claridad las transformaciones lineales de las afines.
- Para dominar el subapartado conviene relacionar entre sí **Definición de linealidad**, **Consecuencia fundamental: el origen permanece fijo**, **Qué operaciones son lineales**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="1-3-5-errores-comunes"></a>

### 1.3.5. Errores comunes

- Suponer que cualquier transformación escrita con matrices y sumas es lineal.
- Olvidar que una transformación lineal debe enviar el origen al origen.

<a id="1-3-6-mini-resumen"></a>

### 1.3.6. Mini resumen

La linealidad preserva combinaciones lineales y obliga a que el origen permanezca fijo, lo que permite distinguir con claridad las transformaciones lineales de las afines.

<a id="1-3-7-conexiones-otros-apartados"></a>

### 1.3.7. Conexiones con otros apartados

- [1.2. Producto matriz-vector](#1-2-producto-matriz-vector) — aporta el contexto inmediatamente anterior para entender este concepto.
- [1.4. Interpretación geométrica de una matriz y cambio de base](#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base) — continúa la progresión conceptual a partir de este resultado.
- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="1-3-8-relaciones-disciplinas"></a>

### 1.3.8. Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — implementación numérica con NumPy y comprobaciones matriciales.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — puntos, vectores y cambios de base aparecen continuamente en geometría de cámara.

<a id="1-3-9-siguiente-lectura"></a>

### 1.3.9. Siguiente lectura recomendada

Continúa con [1.4. Interpretación geométrica de una matriz y cambio de base](#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base).

<a id="1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base"></a>

## 1.4. Interpretación geométrica de una matriz y cambio de base

Las columnas de una matriz indican dónde terminan los vectores de la base después de la transformación y permiten conectar transformación geométrica, representación de coordenadas y cambio de base.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["1.4. Interpretación geométrica de una matriz y cambio de base"]
    A --> N1["1.4.1. Las columnas son las imágenes de los vectores de la base"]
    A --> N2["1.4.2. Base y coordenadas"]
    A --> N3["1.4.3. Determinante e interpretación del área"]
```


<a id="1-4-1-columnas-imagenes-de-la-base"></a>

### 1.4.1. Las columnas son las imágenes de los vectores de la base

Consideremos la base canónica 2D:

```math
e_1=
\begin{bmatrix}1\\0\end{bmatrix},
\qquad
e_2=
\begin{bmatrix}0\\1\end{bmatrix}.
```

Si

```math
A=
\begin{bmatrix}
a & b\\c & d
\end{bmatrix},
```

entonces:

```math
Ae_1=
\begin{bmatrix}a\\c\end{bmatrix},
\qquad
Ae_2=
\begin{bmatrix}b\\d\end{bmatrix}.
```

Es decir, la primera columna indica dónde termina el primer vector de la base y la segunda columna dónde termina el segundo. Como cualquier vector puede escribirse como $p=xe_1+ye_2$, resulta:

```math
Ap=x(Ae_1)+y(Ae_2).
```

Esta interpretación es una de las formas más útiles de “leer” una matriz geométricamente.

<a id="1-4-2-base-y-coordenadas"></a>

### 1.4.2. Base y coordenadas

Una base define los ejes con los que describimos un vector. Cambiar de base no tiene por qué mover el vector físico; puede cambiar únicamente sus coordenadas.

Esta idea anticipa la diferencia entre:

- **transformación activa:** se modifica geométricamente el vector dentro de un frame fijo;
- **transformación pasiva:** se mantiene el vector físico y cambian las coordenadas porque cambiamos de frame.

Ambas interpretaciones estarán presentes en robótica, por lo que más adelante se formalizarán con notación de frames.

<a id="1-4-3-determinante-y-area"></a>

### 1.4.3. Determinante e interpretación del área

En 2D, $|\det(A)|$ indica el factor por el que una transformación lineal modifica las áreas. Si $\det(A)=1$, conserva áreas orientadas; si es negativo, además invierte la orientación. En una matriz de rotación propia, el determinante es $+1$.

**Código del apartado:**

- [04_interpretacion_geometrica_matriz_cambio_base.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/01_fundamentos/04_interpretacion_geometrica_matriz_cambio_base.py) — El programa parte de la base canónica $e_1,e_2$ y muestra cómo $Ae_1$ y $Ae_2$ coinciden exactamente con las dos columnas de $A$. El paralelogramo generado por esas columnas permite visualizar el factor de área $|\det(A)|$. Después mantiene fijo un vector físico $p$ mientras modifica la base utilizada para describirlo, calculando sus nuevas coordenadas en esa base. El estado final compara explícitamente la interpretación activa $p\mapsto Ap$ con el cambio pasivo de coordenadas.

![Resultado del apartado 1.4: columnas, determinante y cambio de base](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/01_fundamentos/04_interpretacion_geometrica_matriz_cambio_base.png)

> La imagen final contrasta las dos lecturas de una matriz: las columnas definen los vectores de la nueva base y, al mismo tiempo, una aplicación activa de $A$ puede mover geométricamente un vector. El paralelogramo asociado a las columnas permite interpretar también el determinante como factor de área.

[04_interpretacion_geometrica_matriz_cambio_base.webm](https://github.com/user-attachments/assets/cfda8446-d736-4ada-a9fb-5f5419d3b5e2)

> El vídeo comienza con la base canónica y transforma progresivamente sus vectores hasta convertirlos en las columnas de $A$, mostrando simultáneamente el cambio de área. Después mantiene fijo el vector $p$ mientras cambia la base y sus coordenadas, y finaliza comparando transformación activa y cambio de base.

---

<a id="1-4-4-ideas-importantes"></a>

### 1.4.4. Ideas importantes

- Las columnas de una matriz indican dónde terminan los vectores de la base después de la transformación y permiten conectar transformación geométrica, representación de coordenadas y cambio de base.
- Para dominar el subapartado conviene relacionar entre sí **Las columnas son las imágenes de los vectores de la base**, **Base y coordenadas**, **Determinante e interpretación del área**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="1-4-5-errores-comunes"></a>

### 1.4.5. Errores comunes

- Mezclar una rotación activa del objeto con un cambio pasivo de coordenadas.
- Aplicar una transposición o una inversa sin justificar qué dirección de transformación se necesita.

<a id="1-4-6-mini-resumen"></a>

### 1.4.6. Mini resumen

Las columnas de una matriz indican dónde terminan los vectores de la base después de la transformación y permiten conectar transformación geométrica, representación de coordenadas y cambio de base.

<a id="1-4-7-conexiones-otros-apartados"></a>

### 1.4.7. Conexiones con otros apartados

- [1.3. Transformaciones lineales y principio de superposición](#1-3-transformaciones-lineales-y-principio-de-superposicion) — aporta el contexto inmediatamente anterior para entender este concepto.
- [2.1. Traslación en 2D](#2-1-traslacion-en-2d) — continúa la progresión conceptual a partir de este resultado.
- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="1-4-8-relaciones-disciplinas"></a>

### 1.4.8. Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — implementación numérica con NumPy y comprobaciones matriciales.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — puntos, vectores y cambios de base aparecen continuamente en geometría de cámara.

<a id="1-4-9-siguiente-lectura"></a>

### 1.4.9. Siguiente lectura recomendada

Continúa con [1.5. Mini resumen del apartado 1](#sec-1-mini-resumen).

<a id="sec-1-mini-resumen"></a>

## 1.5. Mini resumen del apartado 1

Los fundamentos establecen la lectura geométrica de matrices, puntos y vectores. La idea esencial es separar el objeto geométrico de sus coordenadas, comprender el producto matriz-vector y reconocer qué propiedades hacen que una transformación sea lineal. Con esta base se pueden interpretar las columnas de una matriz y razonar correctamente sobre cambios de base.

### 1.5.1. Ideas fundamentales

- [1.1. Puntos, vectores y transformaciones geométricas](#1-1-puntos-vectores-y-transformaciones-geometricas) — Un punto y un vector pueden compartir una representación numérica, pero no el mismo significado geométrico: sus coordenadas dependen del sistema de referencia y una dirección no debe comportarse como una posición ante una traslación.
- [1.2. Producto matriz-vector](#1-2-producto-matriz-vector) — El producto matriz-vector puede interpretarse como una aplicación lineal y, a la vez, como una combinación lineal de las columnas de la matriz; ambas lecturas serán esenciales en rotaciones y cambios de base.
- [1.3. Transformaciones lineales y principio de superposición](#1-3-transformaciones-lineales-y-principio-de-superposicion) — La linealidad preserva combinaciones lineales y obliga a que el origen permanezca fijo, lo que permite distinguir con claridad las transformaciones lineales de las afines.
- [1.4. Interpretación geométrica de una matriz y cambio de base](#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base) — Las columnas de una matriz indican dónde terminan los vectores de la base después de la transformación y permiten conectar transformación geométrica, representación de coordenadas y cambio de base.

### 1.5.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [2.1. Traslación en 2D](#2-1-traslacion-en-2d). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="2-transformaciones-basicas-en-2d"></a>

# 2. Transformaciones básicas en 2D

En 2D se pueden visualizar con claridad las ideas que después se reutilizarán en 3D. Se mantienen las tres transformaciones de la página original —traslación, rotación y escalado— y se añaden reflexión, cizallamiento y una explicación más sistemática de la composición.

## Bibliografía y enlaces de interés

- [Modern Robotics — Rotation Matrices, Part 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-2-of-2/) — referencia para diferenciar rotación y cambio de sistema de referencia.
- [MIT OpenCourseWare — Linear Transformations and their Matrices](https://ocw.mit.edu/courses/18-06sc-linear-algebra-fall-2011/pages/positive-definite-matrices-and-applications/linear-transformations-and-their-matrices/) — fundamento de transformaciones lineales.
- [OpenCV — Geometric Transformations of Images](https://docs.opencv.org/4.10.0/dd/d52/tutorial_js_geometric_transformations.html) — ejemplos prácticos de escalado, afinidades y transformaciones geométricas 2D.

## 🧠 Mapa del apartado 2

```mermaid
flowchart LR
    A["2. Transformaciones 2D"] --> B["2.1. Traslación"]
    A --> C["2.2. Rotación"]
    A --> D["2.3. Escalado"]
    A --> E["2.4. Reflexión y cizalla"]
    A --> F["2.5. Composición y orden"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-1-traslacion-en-2d" "Ir a 2.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-2-rotacion-en-2d" "Ir a 2.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-3-escalado-en-2d" "Ir a 2.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-4-reflexion-y-cizallamiento" "Ir a 2.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#2-5-composicion-y-orden-de-las-transformaciones-2d" "Ir a 2.5"
```

<a id="2-1-traslacion-en-2d"></a>

## 2.1. Traslación en 2D

La traslación desplaza todos los puntos por el mismo vector y no puede representarse mediante una matriz lineal 2×2 aplicada directamente a coordenadas cartesianas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["2.1. Traslación en 2D"]
    A --> N1["2.1.1. Definición vectorial"]
    A --> N2["2.1.2. Ejemplo numérico"]
    A --> N3["2.1.3. Por qué una matriz 2×2 no basta"]
```


<a id="2-1-1-definicion-vectorial"></a>

### 2.1.1. Definición vectorial

Una traslación desplaza todos los puntos la misma cantidad. Para un punto

```math
p_1=\begin{bmatrix}x_1\\y_1\end{bmatrix}
```

y un vector de traslación

```math
t=\begin{bmatrix}\Delta x\\\Delta y\end{bmatrix},
```

la nueva posición es:

```math
p_2=p_1+t.
```

La orientación y la forma de una figura no cambian; únicamente cambia su posición.

<a id="2-1-2-ejemplo-numerico"></a>

### 2.1.2. Ejemplo numérico

Para

```math
p_1=\begin{bmatrix}3\\2\end{bmatrix},
\qquad
t=\begin{bmatrix}5\\-1\end{bmatrix},
```

se obtiene:

```math
p_2=
\begin{bmatrix}3\\2\end{bmatrix}
+
\begin{bmatrix}5\\-1\end{bmatrix}
=
\begin{bmatrix}8\\1\end{bmatrix}.
```

Este ejemplo se conserva de la versión original porque muestra con claridad que la traslación necesita una suma externa.

<a id="2-1-3-limitacion-de-una-matriz-2x2"></a>

### 2.1.3. Por qué una matriz 2×2 no basta

Podemos escribir:

```math
p_2=Ip_1+t,
```

pero no existe una matriz fija $2\times2$ tal que $p_2=Ap_1$ represente una traslación no nula para todos los puntos. La razón formal se verá en el apartado 4: $A0=0$, mientras que una traslación cumple $f(0)=t$.

**Código del apartado:**

- [01_traslacion_2d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/02_transformaciones_2d/01_traslacion_2d.py) — El programa parte del mismo ejemplo numérico del subapartado, con $p_1=[3,2]^T$ y $t=[5,-1]^T$. Aplica progresivamente $p_2=p_1+t$ tanto al punto como a todos los vértices de un triángulo, mostrando que cada punto recibe exactamente el mismo desplazamiento. La figura cambia de posición, pero mantiene forma y orientación. El estado final destaca además que el origen también se desplazaría a $t$, conectando visualmente con la limitación de una transformación de la forma $p\mapsto Ap$.

![Resultado del apartado 2.1: traslación en 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/02_transformaciones_2d/01_traslacion_2d.png)

> La imagen muestra el punto y el triángulo en sus posiciones inicial y final, unidos por el mismo vector de traslación $t$. Se aprecia que la operación modifica la posición sin rotar ni deformar la figura.

[01_traslacion_2d.webm](https://github.com/user-attachments/assets/cc1ca6b4-504f-47b5-ad3b-64d636772b6f)

> El vídeo muestra cómo el punto y todos los vértices del triángulo se desplazan simultáneamente mediante la suma del vector $t$. Durante el movimiento se observa que la forma y la orientación permanecen constantes y que la traslación actúa de la misma manera sobre todos los puntos.

<a id="2-1-4-ideas-importantes"></a>

### 2.1.4. Ideas importantes

- La traslación desplaza todos los puntos por el mismo vector y no puede representarse mediante una matriz lineal 2×2 aplicada directamente a coordenadas cartesianas.
- Para dominar el subapartado conviene relacionar entre sí **Definición vectorial**, **Ejemplo numérico**, **Por qué una matriz 2×2 no basta**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="2-1-5-errores-comunes"></a>

### 2.1.5. Errores comunes

- Intentar representar una traslación cartesiana pura con una matriz lineal de la misma dimensión.
- Aplicar una traslación a una dirección como si fuera un punto.

<a id="2-1-6-mini-resumen"></a>

### 2.1.6. Mini resumen

La traslación desplaza todos los puntos por el mismo vector y no puede representarse mediante una matriz lineal 2×2 aplicada directamente a coordenadas cartesianas.

<a id="2-1-7-conexiones-otros-apartados"></a>

### 2.1.7. Conexiones con otros apartados

- [1.4. Interpretación geométrica de una matriz y cambio de base](#1-4-interpretacion-geometrica-de-una-matriz-y-cambio-de-base) — aporta el contexto inmediatamente anterior para entender este concepto.
- [2.2. Rotación en 2D](#2-2-rotacion-en-2d) — continúa la progresión conceptual a partir de este resultado.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="2-1-8-relaciones-disciplinas"></a>

### 2.1.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — transformaciones 2D, afinidades y homografías actúan sobre imágenes y planos.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — las demos permiten verificar visualmente el orden y efecto de cada matriz.

<a id="2-1-9-siguiente-lectura"></a>

### 2.1.9. Siguiente lectura recomendada

Continúa con [2.2. Rotación en 2D](#2-2-rotacion-en-2d).

<a id="2-2-rotacion-en-2d"></a>

## 2.2. Rotación en 2D

Una rotación 2D preserva distancias y ángulos, y su signo, sentido y orden deben interpretarse siempre de acuerdo con la convención elegida.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["2.2. Rotación en 2D"]
    A --> N1["2.2.1. Rotación activa y sentido positivo"]
    A --> N2["2.2.2. De dónde salen seno y coseno"]
    A --> N3["2.2.3. Ejemplo numérico de 90°"]
    A --> N4["2.2.4. Propiedades geométricas"]
```


<a id="2-2-1-convencion-activa"></a>

### 2.2.1. Rotación activa y sentido positivo

Para una rotación **activa** de un vector un ángulo $\theta$ alrededor del origen, con vectores columna y ángulo positivo antihorario:

```math
R(\theta)=
\begin{bmatrix}
\cos\theta & -\sin\theta\\
\sin\theta & \cos\theta
\end{bmatrix}.
```

La transformación es:

```math
p_2=R(\theta)p_1.
```

La versión anterior de la wiki utilizaba principalmente la matriz transpuesta porque interpretaba la operación como cambio pasivo de sistema de coordenadas. Ambas expresiones son correctas si la convención se especifica:

```math
R_{pasiva}(\theta)=R_{activa}(\theta)^T=R_{activa}(-\theta).
```

<a id="2-2-2-origen-de-seno-y-coseno"></a>

### 2.2.2. De dónde salen seno y coseno

La primera columna de $R(\theta)$ es la imagen del vector $e_x=[1,0]^T$ después de rotarlo:

```math
R(\theta)e_x=
\begin{bmatrix}
\cos\theta\\\sin\theta
\end{bmatrix}.
```

La segunda columna es la imagen de $e_y=[0,1]^T$:

```math
R(\theta)e_y=
\begin{bmatrix}
-\sin\theta\\\cos\theta
\end{bmatrix}.
```

Por tanto, la matriz se construye colocando como columnas los nuevos ejes rotados expresados en el frame original.

<a id="2-2-3-ejemplo-90-grados"></a>

### 2.2.3. Ejemplo numérico de 90°

Para $p=[2,1]^T$ y una rotación activa de $90^\circ$:

```math
R(90^\circ)=
\begin{bmatrix}
0 & -1\\1 & 0
\end{bmatrix}
```

```math
p_2=
\begin{bmatrix}
0 & -1\\1 & 0
\end{bmatrix}
\begin{bmatrix}2\\1\end{bmatrix}
=
\begin{bmatrix}-1\\2\end{bmatrix}.
```

Si en vez de rotar el punto cambiamos las coordenadas a un frame girado $+90^\circ$, aparecerá la transpuesta y obtendremos $[1,-2]^T$, que era el resultado de la convención pasiva usada en la versión original.

<a id="2-2-4-propiedades-geometricas"></a>

### 2.2.4. Propiedades geométricas

Una rotación conserva longitudes y ángulos. También cumple $R^TR=I$ y $\det(R)=1$. En 2D, su inversa corresponde a rotar el ángulo opuesto:

```math
R^{-1}(\theta)=R^T(\theta)=R(-\theta).
```

**Código del apartado:**

- [02_rotacion_2d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/02_transformaciones_2d/02_rotacion_2d.py) — El programa construye $R(\theta)$ para una rotación activa y hace variar $\theta$ desde $0$ hasta $90^\circ$, utilizando el ejemplo $p=[2,1]^T$. Al mismo tiempo rota el punto, una figura y los vectores de la base, de forma que las columnas de $R$ se identifican con $Re_x$ y $Re_y$. También muestra el arco angular y comprueba las propiedades $R^TR=I$, $\det(R)=1$ y conservación de la norma. En la fase final mantiene fijo el punto y gira el frame para contrastar la rotación activa con el cambio pasivo de coordenadas.

![Resultado del apartado 2.2: rotación en 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/02_transformaciones_2d/02_rotacion_2d.png)

> La imagen final contrasta las dos convenciones tratadas en el subapartado: la rotación activa mueve geométricamente el punto mediante $R(\theta)$, mientras que el cambio pasivo mantiene el punto fijo y modifica sus coordenadas respecto al frame rotado.

[02_rotacion_2d.webm](https://github.com/user-attachments/assets/3ac2680e-429e-4aa8-afb3-aa600080908b)

> El vídeo muestra cómo aumenta progresivamente $\theta$ y cómo evolucionan simultáneamente el punto, la figura, las columnas de $R(\theta)$ y el arco de rotación. Después se comprueban las propiedades geométricas y se termina comparando la interpretación activa con el cambio pasivo de sistema de referencia.

<a id="2-2-5-ideas-importantes"></a>

### 2.2.5. Ideas importantes

- Una rotación 2D preserva distancias y ángulos, y su signo, sentido y orden deben interpretarse siempre de acuerdo con la convención elegida.
- Para dominar el subapartado conviene relacionar entre sí **Rotación activa y sentido positivo**, **De dónde salen seno y coseno**, **Ejemplo numérico de 90°**, **Propiedades geométricas**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="2-2-6-errores-comunes"></a>

### 2.2.6. Errores comunes

- Mezclar convenciones de ejes, signos o secuencias de rotación.
- Suponer que las rotaciones conmutan o ignorar si los ángulos están en grados o radianes.

<a id="2-2-7-mini-resumen"></a>

### 2.2.7. Mini resumen

Una rotación 2D preserva distancias y ángulos, y su signo, sentido y orden deben interpretarse siempre de acuerdo con la convención elegida.

<a id="2-2-8-conexiones-otros-apartados"></a>

### 2.2.8. Conexiones con otros apartados

- [2.1. Traslación en 2D](#2-1-traslacion-en-2d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [2.3. Escalado en 2D](#2-3-escalado-en-2d) — continúa la progresión conceptual a partir de este resultado.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="2-2-9-relaciones-disciplinas"></a>

### 2.2.9. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — transformaciones 2D, afinidades y homografías actúan sobre imágenes y planos.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — las demos permiten verificar visualmente el orden y efecto de cada matriz.

<a id="2-2-10-siguiente-lectura"></a>

### 2.2.10. Siguiente lectura recomendada

Continúa con [2.3. Escalado en 2D](#2-3-escalado-en-2d).

<a id="2-3-escalado-en-2d"></a>

## 2.3. Escalado en 2D

El escalado modifica la magnitud de las coordenadas de forma uniforme o por ejes; salvo el caso de escala unitaria, no representa un movimiento rígido.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["2.3. Escalado en 2D"]
    A --> N1["2.3.1. Matriz de escalado"]
    A --> N2["2.3.2. Escalado uniforme y no uniforme"]
    A --> N3["2.3.3. Escalas negativas y determinante"]
```


<a id="2-3-1-matriz-de-escalado"></a>

### 2.3.1. Matriz de escalado

Si el eje $x$ se multiplica por $s_x$ y el eje $y$ por $s_y$:

```math
S=
\begin{bmatrix}
s_x & 0\\0 & s_y
\end{bmatrix},
\qquad
p_2=Sp_1.
```

El escalado es lineal porque mantiene el origen fijo y respeta combinaciones lineales.

<a id="2-3-2-uniforme-y-no-uniforme"></a>

### 2.3.2. Escalado uniforme y no uniforme

Si $s_x=s_y=s$, el escalado es uniforme y conserva la forma y los ángulos. Si $s_x\neq s_y$, la figura se estira de forma diferente en cada eje y los ángulos generales no se conservan.

Conservando el ejemplo original:

```math
S=
\begin{bmatrix}
2 & 0\\0 & 0.5
\end{bmatrix},
\qquad
p=\begin{bmatrix}3\\4\end{bmatrix},
```

obtenemos:

```math
Sp=
\begin{bmatrix}6\\2\end{bmatrix}.
```

<a id="2-3-3-escalas-negativas-y-determinante"></a>

### 2.3.3. Escalas negativas y determinante

Un factor de escala negativo incorpora una reflexión respecto al eje correspondiente. Además:

```math
\det(S)=s_xs_y.
```

Su valor absoluto indica cómo cambia el área. Por ejemplo, $s_x=2$ y $s_y=0.5$ producen $\det(S)=1$: la forma cambia, pero el área total se conserva.

**Código del apartado:**

- [03_escalado_2d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/02_transformaciones_2d/03_escalado_2d.py) — El programa compara sobre la misma figura los tres casos desarrollados en este subapartado. Primero aplica un escalado uniforme con $s_x=s_y$, mostrando que la figura cambia de tamaño sin deformarse. Después reproduce el ejemplo $S=\mathrm{diag}(2,0.5)$ y $p=[3,4]^T$, obteniendo $Sp=[6,2]^T$ mientras el eje $x$ se estira y el eje $y$ se comprime. Finalmente hace variar $s_x$ hasta un valor negativo para mostrar cómo aparece una reflexión y cómo cambia el signo del determinante.

![Resultado del apartado 2.3: escalado en 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/02_transformaciones_2d/03_escalado_2d.png)

> La imagen resume los tres comportamientos: escalado uniforme, escalado no uniforme y escala negativa. La comparación permite ver cómo los factores $s_x$ y $s_y$ controlan independientemente cada eje y cómo $\det(S)=s_xs_y$ se relaciona con el área y la orientación.

[03_escalado_2d.webm](https://github.com/user-attachments/assets/cced005e-232b-4b5a-be0f-029e304db4ae)

> El vídeo muestra primero un escalado uniforme, después la transición al escalado no uniforme del ejemplo numérico y, por último, cómo un factor de escala atraviesa cero y se vuelve negativo, produciendo la reflexión respecto al eje correspondiente.

<a id="2-3-4-ideas-importantes"></a>

### 2.3.4. Ideas importantes

- El escalado modifica la magnitud de las coordenadas de forma uniforme o por ejes; salvo el caso de escala unitaria, no representa un movimiento rígido.
- Para dominar el subapartado conviene relacionar entre sí **Matriz de escalado**, **Escalado uniforme y no uniforme**, **Escalas negativas y determinante**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="2-3-5-errores-comunes"></a>

### 2.3.5. Errores comunes

- Tratar una deformación como si fuera una pose rígida.
- Interpretar el determinante sin considerar si existe cambio de escala u orientación.

<a id="2-3-6-mini-resumen"></a>

### 2.3.6. Mini resumen

El escalado modifica la magnitud de las coordenadas de forma uniforme o por ejes; salvo el caso de escala unitaria, no representa un movimiento rígido.

<a id="2-3-7-conexiones-otros-apartados"></a>

### 2.3.7. Conexiones con otros apartados

- [2.2. Rotación en 2D](#2-2-rotacion-en-2d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [2.4. Reflexión y cizallamiento](#2-4-reflexion-y-cizallamiento) — continúa la progresión conceptual a partir de este resultado.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="2-3-8-relaciones-disciplinas"></a>

### 2.3.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — transformaciones 2D, afinidades y homografías actúan sobre imágenes y planos.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — las demos permiten verificar visualmente el orden y efecto de cada matriz.

<a id="2-3-9-siguiente-lectura"></a>

### 2.3.9. Siguiente lectura recomendada

Continúa con [2.4. Reflexión y cizallamiento](#2-4-reflexion-y-cizallamiento).

<a id="2-4-reflexion-y-cizallamiento"></a>

## 2.4. Reflexión y cizallamiento

Reflexiones y cizallamientos muestran que una matriz puede alterar orientación o forma sin ser una rotación, y que el determinante ayuda a distinguir parte de ese comportamiento geométrico.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["2.4. Reflexión y cizallamiento"]
    A --> N1["2.4.1. Reflexiones"]
    A --> N2["2.4.2. Cizallamiento o shear"]
    A --> N3["2.4.3. Ejemplo geométrico"]
```


<a id="2-4-1-reflexiones"></a>

### 2.4.1. Reflexiones

Una reflexión respecto al eje $x$ puede escribirse:

```math
F_x=
\begin{bmatrix}
1 & 0\\0 & -1
\end{bmatrix}.
```

Respecto al eje $y$:

```math
F_y=
\begin{bmatrix}
-1 & 0\\0 & 1
\end{bmatrix}.
```

Estas matrices son lineales, pero tienen determinante $-1$, por lo que invierten la orientación del sistema.

<a id="2-4-2-cizalla"></a>

### 2.4.2. Cizallamiento o shear

Una cizalla horizontal puede representarse como:

```math
H_x(k)=
\begin{bmatrix}
1 & k\\0 & 1
\end{bmatrix}.
```

Entonces:

```math
x'=x+ky,
\qquad y'=y.
```

La versión original introducía la cizalla dentro de las transformaciones afines. Aquí aparece antes para que el lector la conozca como transformación lineal elemental; después se verá cómo integrarla junto a una traslación dentro de una matriz homogénea.

<a id="2-4-3-ejemplo-geometrico"></a>

### 2.4.3. Ejemplo geométrico

Con $k=2$ y $p=[1,3]^T$:

```math
H_x(2)p=
\begin{bmatrix}
1 & 2\\0 & 1
\end{bmatrix}
\begin{bmatrix}1\\3\end{bmatrix}
=
\begin{bmatrix}7\\3\end{bmatrix}.
```

Las rectas paralelas siguen siendo paralelas, pero los ángulos y longitudes pueden cambiar.

**Código del apartado:**

- [04_reflexion_cizallamiento.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/02_transformaciones_2d/04_reflexion_cizallamiento.py) — El programa comienza transformando progresivamente una figura mediante $F_x=\mathrm{diag}(1,-1)$, de modo que la coordenada $y$ cambia de signo y la orientación queda invertida, con determinante $-1$. Después vuelve a la identidad y hace crecer el parámetro $k$ de la cizalla horizontal $H_x(k)$ hasta $k=2$, reproduciendo el ejemplo $p=[1,3]^T\mapsto[7,3]^T$. La cuadrícula permite observar que las rectas paralelas continúan siendo paralelas aunque cambien ángulos y longitudes.

![Resultado del apartado 2.4: reflexión y cizallamiento](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/02_transformaciones_2d/04_reflexion_cizallamiento.png)

> La imagen compara el efecto final de ambas transformaciones sobre la misma geometría: la reflexión invierte la orientación respecto al eje $x$, mientras que la cizalla inclina la figura manteniendo el paralelismo de las rectas.

[04_reflexion_cizallamiento.webm](https://github.com/user-attachments/assets/82284394-eddb-496f-a91e-07653ace4653)

> El vídeo muestra primero cómo la figura atraviesa progresivamente la reflexión respecto al eje $x$. A continuación se reinicia desde la identidad y aumenta el parámetro $k$ de la cizalla, haciendo visible la relación $x'=x+ky$ mientras la coordenada $y$ permanece inalterada.

<a id="2-4-4-ideas-importantes"></a>

### 2.4.4. Ideas importantes

- Reflexiones y cizallamientos muestran que una matriz puede alterar orientación o forma sin ser una rotación, y que el determinante ayuda a distinguir parte de ese comportamiento geométrico.
- Para dominar el subapartado conviene relacionar entre sí **Reflexiones**, **Cizallamiento o shear**, **Ejemplo geométrico**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="2-4-5-errores-comunes"></a>

### 2.4.5. Errores comunes

- Tratar una deformación como si fuera una pose rígida.
- Interpretar el determinante sin considerar si existe cambio de escala u orientación.

<a id="2-4-6-mini-resumen"></a>

### 2.4.6. Mini resumen

Reflexiones y cizallamientos muestran que una matriz puede alterar orientación o forma sin ser una rotación, y que el determinante ayuda a distinguir parte de ese comportamiento geométrico.

<a id="2-4-7-conexiones-otros-apartados"></a>

### 2.4.7. Conexiones con otros apartados

- [2.3. Escalado en 2D](#2-3-escalado-en-2d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [2.5. Composición y orden de las transformaciones 2D](#2-5-composicion-y-orden-de-las-transformaciones-2d) — continúa la progresión conceptual a partir de este resultado.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="2-4-8-relaciones-disciplinas"></a>

### 2.4.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — transformaciones 2D, afinidades y homografías actúan sobre imágenes y planos.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — las demos permiten verificar visualmente el orden y efecto de cada matriz.

<a id="2-4-9-siguiente-lectura"></a>

### 2.4.9. Siguiente lectura recomendada

Continúa con [2.5. Composición y orden de las transformaciones 2D](#2-5-composicion-y-orden-de-las-transformaciones-2d).

<a id="2-5-composicion-y-orden-de-las-transformaciones-2d"></a>

## 2.5. Composición y orden de las transformaciones 2D

La composición de transformaciones se expresa mediante productos matriciales cuyo orden importa; con vectores columna, la operación situada más a la derecha actúa primero.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["2.5. Composición y orden de las transformaciones 2D"]
    A --> N1["2.5.1. Composición de transformaciones lineales"]
    A --> N2["2.5.2. La multiplicación no es conmutativa"]
    A --> N3["2.5.3. El problema de incluir traslaciones"]
```


<a id="2-5-1-composicion-lineal"></a>

### 2.5.1. Composición de transformaciones lineales

Si primero aplicamos $A_1$ y después $A_2$:

```math
p_2=A_1p_1,
```

```math
p_3=A_2p_2=A_2A_1p_1.
```

La transformación equivalente es:

```math
A_{total}=A_2A_1.
```

Con vectores columna, la operación que ocurre primero aparece más a la derecha.

<a id="2-5-2-no-conmutatividad"></a>

### 2.5.2. La multiplicación no es conmutativa

En general:

```math
A_2A_1\neq A_1A_2.
```

Por ejemplo, escalar respecto al origen y después rotar puede producir un resultado distinto a rotar primero y escalar después si el escalado no es uniforme. Cuando se introduce una traslación, el efecto del orden es todavía más visible.

<a id="2-5-3-preparacion-para-homogeneas"></a>

### 2.5.3. El problema de incluir traslaciones

Las transformaciones lineales se componen limpiamente mediante productos matriciales, pero una traslación obliga a escribir $Ap+t$. Esta diferencia motiva las matrices homogéneas: queremos que rotación, traslación y otras transformaciones puedan concatenarse usando un único mecanismo algebraico.

**Código del apartado:**

- [05_composicion_orden.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/02_transformaciones_2d/05_composicion_orden.py) — El programa utiliza una rotación de $45^\circ$ y un escalado no uniforme $S=\mathrm{diag}(2,0.5)$ para ejecutar los dos órdenes posibles. Primero aplica $S$ y después $R$, obteniendo $RS$; luego repite desde la figura original aplicando primero $R$ y después $S$, obteniendo $SR$. Los dos resultados se superponen para visualizar que $RS\neq SR$. La última fase añade una traslación como término externo $Ap+t$, mostrando por qué las transformaciones lineales se concatenan mediante productos matriciales pero la traslación todavía requiere un mecanismo adicional.

![Resultado del apartado 2.5: composición y orden](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/02_transformaciones_2d/05_composicion_orden.png)

> La imagen final muestra una transformación lineal compuesta junto con una traslación añadida externamente. Resume el problema que conduce al siguiente bloque de la wiki: mientras rotación y escalado pueden agruparse en una única matriz, la traslación sigue apareciendo como el término separado $t$.

[05_composicion_orden.webm](https://github.com/user-attachments/assets/66785a37-1d68-407b-a60e-780de9b2197d)

> El vídeo ejecuta primero `escalar → rotar` y después `rotar → escalar`, regresando a la figura inicial entre ambas secuencias. Finalmente superpone $RS$ y $SR$ para hacer visible la no conmutatividad y termina añadiendo una traslación externa para motivar la posterior introducción de coordenadas homogéneas.

---

<a id="2-5-4-ideas-importantes"></a>

### 2.5.4. Ideas importantes

- La composición de transformaciones se expresa mediante productos matriciales cuyo orden importa; con vectores columna, la operación situada más a la derecha actúa primero.
- Para dominar el subapartado conviene relacionar entre sí **Composición de transformaciones lineales**, **La multiplicación no es conmutativa**, **El problema de incluir traslaciones**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="2-5-5-errores-comunes"></a>

### 2.5.5. Errores comunes

- Multiplicar en el orden intuitivo de lectura sin respetar que, con vectores columna, la derecha actúa primero.
- Suponer conmutatividad y cambiar el orden de dos transformaciones sin comprobar el significado geométrico.

<a id="2-5-6-mini-resumen"></a>

### 2.5.6. Mini resumen

La composición de transformaciones se expresa mediante productos matriciales cuyo orden importa; con vectores columna, la operación situada más a la derecha actúa primero.

<a id="2-5-7-conexiones-otros-apartados"></a>

### 2.5.7. Conexiones con otros apartados

- [2.4. Reflexión y cizallamiento](#2-4-reflexion-y-cizallamiento) — aporta el contexto inmediatamente anterior para entender este concepto.
- [3.1. Traslación en 3D](#3-1-traslacion-en-3d) — continúa la progresión conceptual a partir de este resultado.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="2-5-8-relaciones-disciplinas"></a>

### 2.5.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — transformaciones 2D, afinidades y homografías actúan sobre imágenes y planos.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — las demos permiten verificar visualmente el orden y efecto de cada matriz.

<a id="2-5-9-siguiente-lectura"></a>

### 2.5.9. Siguiente lectura recomendada

Continúa con [2.6. Mini resumen del apartado 2](#sec-2-mini-resumen).

<a id="sec-2-mini-resumen"></a>

## 2.6. Mini resumen del apartado 2

En 2D aparecen de forma visual las operaciones que después se reutilizan en 3D: traslación, rotación, escalado, reflexión y cizallamiento. El punto clave es distinguir cuáles son lineales, cuáles son rígidas y cómo la composición depende del orden de los productos.

### 2.6.1. Ideas fundamentales

- [2.1. Traslación en 2D](#2-1-traslacion-en-2d) — La traslación desplaza todos los puntos por el mismo vector y no puede representarse mediante una matriz lineal 2×2 aplicada directamente a coordenadas cartesianas.
- [2.2. Rotación en 2D](#2-2-rotacion-en-2d) — Una rotación 2D preserva distancias y ángulos, y su signo, sentido y orden deben interpretarse siempre de acuerdo con la convención elegida.
- [2.3. Escalado en 2D](#2-3-escalado-en-2d) — El escalado modifica la magnitud de las coordenadas de forma uniforme o por ejes; salvo el caso de escala unitaria, no representa un movimiento rígido.
- [2.4. Reflexión y cizallamiento](#2-4-reflexion-y-cizallamiento) — Reflexiones y cizallamientos muestran que una matriz puede alterar orientación o forma sin ser una rotación, y que el determinante ayuda a distinguir parte de ese comportamiento geométrico.
- [2.5. Composición y orden de las transformaciones 2D](#2-5-composicion-y-orden-de-las-transformaciones-2d) — La composición de transformaciones se expresa mediante productos matriciales cuyo orden importa; con vectores columna, la operación situada más a la derecha actúa primero.

### 2.6.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [3.1. Traslación en 3D](#3-1-traslacion-en-3d). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="3-transformaciones-basicas-en-3d"></a>

# 3. Transformaciones básicas en 3D

El paso a 3D introduce una dificultad nueva: una orientación ya no se describe con un único ángulo. Aun así, traslación y escalado son extensiones directas de 2D, y las rotaciones elementales se construyen alrededor de los ejes $X$, $Y$ y $Z$.

## Bibliografía y enlaces de interés

- [Modern Robotics — Rotation Matrices, Part 1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-1-of-2/) — propiedades de las matrices de rotación y definición de $SO(3)$.
- [Modern Robotics — Rotation Matrices, Part 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-2-of-2/) — composición y cambio de frame.
- [Joan Solà — Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508) — referencia extensa sobre rotaciones 3D, matrices y cuaterniones.

## 🧠 Mapa del apartado 3

```mermaid
flowchart LR
    A["3. Transformaciones 3D"] --> B["3.1. Traslación"]
    A --> C["3.2. Rotaciones X Y Z"]
    A --> D["3.3. Propiedades de R"]
    A --> E["3.4. Escalado"]
    A --> F["3.5. Composición de rotaciones"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-1-traslacion-en-3d" "Ir a 3.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-2-rotaciones-elementales-alrededor-de-x-y-z" "Ir a 3.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-3-propiedades-de-una-matriz-de-rotacion-3d" "Ir a 3.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-4-escalado-en-3d" "Ir a 3.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas" "Ir a 3.5"
```

<a id="3-1-traslacion-en-3d"></a>

## 3.1. Traslación en 3D

La traslación 3D extiende directamente la idea 2D mediante un vector de tres componentes y adquiere significado físico cuando se interpreta como desplazamiento entre orígenes de frames.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["3.1. Traslación en 3D"]
    A --> N1["3.1.1. Definición"]
    A --> N2["3.1.2. Ejemplo numérico"]
    A --> N3["3.1.3. Interpretación en robótica"]
```


<a id="3-1-1-definicion"></a>

### 3.1.1. Definición

Para

```math
P_1=
\begin{bmatrix}X_1\\Y_1\\Z_1\end{bmatrix},
\qquad
t=
\begin{bmatrix}\Delta X\\\Delta Y\\\Delta Z\end{bmatrix},
```

la traslación es:

```math
P_2=P_1+t.
```

Cada componente se desplaza independientemente:

```math
X_2=X_1+\Delta X,
\quad
Y_2=Y_1+\Delta Y,
\quad
Z_2=Z_1+\Delta Z.
```

<a id="3-1-2-ejemplo"></a>

### 3.1.2. Ejemplo numérico

Conservando el ejemplo de la versión original:

```math
P_1=\begin{bmatrix}1\\2\\3\end{bmatrix},
\qquad
t=\begin{bmatrix}4\\-1\\2\end{bmatrix},
```

```math
P_2=\begin{bmatrix}5\\1\\5\end{bmatrix}.
```

<a id="3-1-3-interpretacion-en-robotica"></a>

### 3.1.3. Interpretación en robótica

Un vector de traslación suele describir el desplazamiento entre los orígenes de dos frames. Por ejemplo, una cámara puede estar situada $0.20$ m hacia delante y $0.10$ m por encima del frame `base_link`. Esa información será una parte de la transformación rígida completa; por sí sola no describe la orientación relativa.

**Código del apartado:**

- [01_traslacion_3d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/03_transformaciones_3d/01_traslacion_3d.py) — El programa aplica la regla $p_2=p_1+t$ a un punto y a un cuboide 3D. El frame {A} permanece fijo en el origen y el frame {B} se desplaza siguiendo el vector $t$, manteniendo en todo momento la misma matriz de orientación $R_B=I$. Así se muestra que una traslación modifica únicamente la posición y que todos los puntos del objeto reciben el mismo desplazamiento.

![Resultado del apartado 3.1: traslación en 3D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/03_transformaciones_3d/01_traslacion_3d.png)

> La imagen final muestra los frames {A} y {B} con la misma orientación pero con orígenes distintos, junto con el punto y el cuboide antes y después del desplazamiento. El vector $t$ permite identificar directamente la diferencia de posición entre ambos frames.

[01_traslacion_3d.webm](https://github.com/user-attachments/assets/f72094dc-23d9-448b-8043-265e1eed473a)

> El vídeo muestra cómo el origen del frame {B}, el punto y el cuboide se desplazan progresivamente siguiendo $t$. Durante toda la animación los ejes de {B} permanecen paralelos a los de {A}, dejando claro que la traslación no modifica la orientación.

<a id="3-1-4-ideas-importantes"></a>

### 3.1.4. Ideas importantes

- La traslación 3D extiende directamente la idea 2D mediante un vector de tres componentes y adquiere significado físico cuando se interpreta como desplazamiento entre orígenes de frames.
- Para dominar el subapartado conviene relacionar entre sí **Definición**, **Ejemplo numérico**, **Interpretación en robótica**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="3-1-5-errores-comunes"></a>

### 3.1.5. Errores comunes

- Intentar representar una traslación cartesiana pura con una matriz lineal de la misma dimensión.
- Aplicar una traslación a una dirección como si fuera un punto.

<a id="3-1-6-mini-resumen"></a>

### 3.1.6. Mini resumen

La traslación 3D extiende directamente la idea 2D mediante un vector de tres componentes y adquiere significado físico cuando se interpreta como desplazamiento entre orígenes de frames.

<a id="3-1-7-conexiones-otros-apartados"></a>

### 3.1.7. Conexiones con otros apartados

- [2.5. Composición y orden de las transformaciones 2D](#2-5-composicion-y-orden-de-las-transformaciones-2d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [3.2. Rotaciones elementales alrededor de X, Y y Z](#3-2-rotaciones-elementales-alrededor-de-x-y-z) — continúa la progresión conceptual a partir de este resultado.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="3-1-8-relaciones-disciplinas"></a>

### 3.1.8. Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las orientaciones 3D describen la pose de eslabones y herramientas.
- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación requieren representaciones coherentes para cerrar lazos de control.

<a id="3-1-9-siguiente-lectura"></a>

### 3.1.9. Siguiente lectura recomendada

Continúa con [3.2. Rotaciones elementales alrededor de X, Y y Z](#3-2-rotaciones-elementales-alrededor-de-x-y-z).

<a id="3-2-rotaciones-elementales-alrededor-de-x-y-z"></a>

## 3.2. Rotaciones elementales alrededor de X, Y y Z

Las rotaciones elementales alrededor de X, Y y Z se construyen con la regla de la mano derecha y constituyen los bloques básicos para describir orientaciones 3D.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["3.2. Rotaciones elementales alrededor de X, Y y Z"]
    A --> N1["3.2.1. Regla de la mano derecha"]
    A --> N2["3.2.2. Matrices elementales activas"]
    A --> N3["3.2.3. Ejemplo numérico alrededor de Z"]
    A --> N4["3.2.4. Interpretación visual"]
```


<a id="3-2-1-regla-mano-derecha"></a>

### 3.2.1. Regla de la mano derecha

En 3D se adopta un sistema dextrógiro. El sentido positivo de rotación alrededor de un eje se obtiene apuntando el pulgar de la mano derecha en la dirección positiva del eje; el cierre de los dedos indica el sentido positivo.

Esto evita memorizar signos sin contexto y conecta las matrices con una geometría consistente.

<a id="3-2-2-matrices-elementales"></a>

### 3.2.2. Matrices elementales activas

Usando vectores columna y rotaciones activas:

```math
R_x(\theta)=
\begin{bmatrix}
1 & 0 & 0\\
0 & \cos\theta & -\sin\theta\\
0 & \sin\theta & \cos\theta
\end{bmatrix}
```

```math
R_y(\theta)=
\begin{bmatrix}
\cos\theta & 0 & \sin\theta\\
0 & 1 & 0\\
-\sin\theta & 0 & \cos\theta
\end{bmatrix}
```

```math
R_z(\theta)=
\begin{bmatrix}
\cos\theta & -\sin\theta & 0\\
\sin\theta & \cos\theta & 0\\
0 & 0 & 1
\end{bmatrix}.
```

Las matrices de la versión original correspondían a la convención pasiva, por lo que aparecen transpuestas. En esta versión se muestran las dos interpretaciones de forma explícita y se utiliza la convención activa para las rotaciones elementales.

<a id="3-2-3-ejemplo-rz"></a>

### 3.2.3. Ejemplo numérico alrededor de Z

Sea

```math
P=\begin{bmatrix}1\\2\\3\end{bmatrix}
```

y $\theta=90^\circ$. Entonces:

```math
R_z(90^\circ)=
\begin{bmatrix}
0 & -1 & 0\\
1 & 0 & 0\\
0 & 0 & 1
\end{bmatrix}
```

```math
R_z(90^\circ)P=
\begin{bmatrix}-2\\1\\3\end{bmatrix}.
```

El valor $Z$ no cambia porque la rotación ocurre en el plano $XY$.

<a id="3-2-4-visualizacion"></a>

### 3.2.4. Interpretación visual

**Código del apartado:**

- [02_rotaciones_elementales_xyz.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/03_transformaciones_3d/02_rotaciones_elementales_xyz.py) — El programa construye explícitamente $R_x(\theta)$, $R_y(\theta)$ y $R_z(\theta)$ y las aplica de forma independiente al mismo punto y a un frame completo. En cada fase se mantiene visible el eje de giro, se representa el sentido positivo mediante un arco y se actualizan la matriz y las coordenadas transformadas. La última fase reproduce el caso $R_z(90^\circ)$ para reforzar que una rotación alrededor de $Z$ modifica las componentes $X$ e $Y$ mientras $Z$ permanece inalterada.

![Resultado del apartado 3.2: rotaciones elementales alrededor de X, Y y Z](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/03_transformaciones_3d/02_rotaciones_elementales_xyz.png)

> La imagen final corresponde al ejemplo de $R_z(90^\circ)$: el eje $Z$ permanece fijo mientras los ejes $X$ e $Y$ y el punto se giran en el plano $XY$. La escena permite relacionar directamente la matriz elemental con la regla de la mano derecha.

[02_rotaciones_elementales_xyz.webm](https://github.com/user-attachments/assets/0432db9e-e74d-4984-9a05-55662ae89e07)

> El vídeo estudia secuencialmente $R_x$, $R_y$ y $R_z$. Para cada eje el frame y el punto giran progresivamente, se muestra el eje que permanece fijo y se visualiza el sentido positivo. Entre las primeras rotaciones se vuelve a la identidad para poder estudiar cada matriz elemental por separado.

<a id="3-2-5-ideas-importantes"></a>

### 3.2.5. Ideas importantes

- Las rotaciones elementales alrededor de X, Y y Z se construyen con la regla de la mano derecha y constituyen los bloques básicos para describir orientaciones 3D.
- Para dominar el subapartado conviene relacionar entre sí **Regla de la mano derecha**, **Matrices elementales activas**, **Ejemplo numérico alrededor de Z**, **Interpretación visual**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="3-2-6-errores-comunes"></a>

### 3.2.6. Errores comunes

- Mezclar convenciones de ejes, signos o secuencias de rotación.
- Suponer que las rotaciones conmutan o ignorar si los ángulos están en grados o radianes.

<a id="3-2-7-mini-resumen"></a>

### 3.2.7. Mini resumen

Las rotaciones elementales alrededor de X, Y y Z se construyen con la regla de la mano derecha y constituyen los bloques básicos para describir orientaciones 3D.

<a id="3-2-8-conexiones-otros-apartados"></a>

### 3.2.8. Conexiones con otros apartados

- [3.1. Traslación en 3D](#3-1-traslacion-en-3d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [3.3. Propiedades de una matriz de rotación 3D](#3-3-propiedades-de-una-matriz-de-rotacion-3d) — continúa la progresión conceptual a partir de este resultado.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="3-2-9-relaciones-disciplinas"></a>

### 3.2.9. Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las orientaciones 3D describen la pose de eslabones y herramientas.
- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación requieren representaciones coherentes para cerrar lazos de control.

<a id="3-2-10-siguiente-lectura"></a>

### 3.2.10. Siguiente lectura recomendada

Continúa con [3.3. Propiedades de una matriz de rotación 3D](#3-3-propiedades-de-una-matriz-de-rotacion-3d).

<a id="3-3-propiedades-de-una-matriz-de-rotacion-3d"></a>

## 3.3. Propiedades de una matriz de rotación 3D

Una matriz de rotación válida pertenece a SO(3): es ortogonal, tiene determinante +1 y conserva longitudes, ángulos y orientación.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["3.3. Propiedades de una matriz de rotación 3D"]
    A --> N1["3.3.1. Ortogonalidad"]
    A --> N2["3.3.2. Determinante igual a +1"]
    A --> N3["3.3.3. Conservación de longitudes y ángulos"]
```


<a id="3-3-1-ortogonalidad"></a>

### 3.3.1. Ortogonalidad

Las columnas de una matriz de rotación son vectores unitarios y mutuamente ortogonales. Esto se resume en:

```math
R^TR=RR^T=I.
```

Por tanto:

```math
R^{-1}=R^T.
```

Esta propiedad hace que invertir una orientación sea mucho más barato y estable que invertir una matriz general mediante eliminación gaussiana.

<a id="3-3-2-determinante"></a>

### 3.3.2. Determinante igual a +1

Una matriz ortogonal puede tener determinante $+1$ o $-1$. Las rotaciones propias que conservan la orientación dextrógira cumplen:

```math
\det(R)=1.
```

El conjunto de matrices $3\times3$ que cumplen ortogonalidad y determinante $+1$ se denomina $SO(3)$ y se estudiará con más detalle en el apartado 7.

<a id="3-3-3-conservacion-de-longitudes"></a>

### 3.3.3. Conservación de longitudes y ángulos

Para cualquier vector $v$:

```math
\|Rv\|^2
=(Rv)^T(Rv)
=v^TR^TRv
=v^Tv
=\|v\|^2.
```

Una rotación no cambia la longitud. De forma similar, conserva productos escalares y por tanto ángulos.

**Código del apartado:**

- [03_propiedades_rotacion_3d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/03_transformaciones_3d/03_propiedades_rotacion_3d.py) — El programa genera una orientación 3D válida componiendo rotaciones elementales y aplica esa misma matriz a dos vectores y a un objeto asimétrico. Durante el giro comprueba numéricamente $R^TR=I$, $R^{-1}=R^T$ y $\det(R)=1$. También compara las normas de los vectores antes y después de la transformación y calcula el ángulo entre ellos, mostrando que una rotación cambia la orientación pero no deforma la geometría.

![Resultado del apartado 3.3: propiedades de una matriz de rotación 3D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/03_transformaciones_3d/03_propiedades_rotacion_3d.png)

> La imagen final muestra el objeto y los vectores con una orientación distinta, mientras el panel numérico confirma simultáneamente la ortogonalidad, el determinante unitario y la conservación de normas y ángulos.

[03_propiedades_rotacion_3d.webm](https://github.com/user-attachments/assets/c2d6c591-0228-4642-ac4b-96c9c703b8ac)

> El vídeo hace evolucionar continuamente una matriz de rotación válida mientras gira los dos vectores y el objeto. A la vez se observa que los errores de $R^TR-I$ y $R^{-1}-R^T$ permanecen próximos a cero, $\det(R)$ permanece en $+1$ y las longitudes y el ángulo entre los vectores no cambian.

<a id="3-3-4-ideas-importantes"></a>

### 3.3.4. Ideas importantes

- Una matriz de rotación válida pertenece a SO(3): es ortogonal, tiene determinante +1 y conserva longitudes, ángulos y orientación.
- Para dominar el subapartado conviene relacionar entre sí **Ortogonalidad**, **Determinante igual a +1**, **Conservación de longitudes y ángulos**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="3-3-5-errores-comunes"></a>

### 3.3.5. Errores comunes

- Mezclar convenciones de ejes, signos o secuencias de rotación.
- Suponer que las rotaciones conmutan o ignorar si los ángulos están en grados o radianes.

<a id="3-3-6-mini-resumen"></a>

### 3.3.6. Mini resumen

Una matriz de rotación válida pertenece a SO(3): es ortogonal, tiene determinante +1 y conserva longitudes, ángulos y orientación.

<a id="3-3-7-conexiones-otros-apartados"></a>

### 3.3.7. Conexiones con otros apartados

- [3.2. Rotaciones elementales alrededor de X, Y y Z](#3-2-rotaciones-elementales-alrededor-de-x-y-z) — aporta el contexto inmediatamente anterior para entender este concepto.
- [3.4. Escalado en 3D](#3-4-escalado-en-3d) — continúa la progresión conceptual a partir de este resultado.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="3-3-8-relaciones-disciplinas"></a>

### 3.3.8. Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las orientaciones 3D describen la pose de eslabones y herramientas.
- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación requieren representaciones coherentes para cerrar lazos de control.

<a id="3-3-9-siguiente-lectura"></a>

### 3.3.9. Siguiente lectura recomendada

Continúa con [3.4. Escalado en 3D](#3-4-escalado-en-3d).

<a id="3-4-escalado-en-3d"></a>

## 3.4. Escalado en 3D

El escalado 3D deforma el espacio modificando uno o varios ejes y, por ello, debe distinguirse de una pose rígida aunque también pueda expresarse matricialmente.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["3.4. Escalado en 3D"]
    A --> N1["3.4.1. Matriz de escalado 3D"]
    A --> N2["3.4.2. Ejemplo numérico"]
    A --> N3["3.4.3. Por qué el escalado no forma parte de una pose rígida"]
```


<a id="3-4-1-matriz"></a>

### 3.4.1. Matriz de escalado 3D

```math
S=
\begin{bmatrix}
s_x & 0 & 0\\
0 & s_y & 0\\
0 & 0 & s_z
\end{bmatrix}.
```

Para $P=[X,Y,Z]^T$:

```math
SP=
\begin{bmatrix}
s_xX\\s_yY\\s_zZ
\end{bmatrix}.
```

<a id="3-4-2-ejemplo"></a>

### 3.4.2. Ejemplo numérico

Con el ejemplo original:

```math
S=
\begin{bmatrix}
2 & 0 & 0\\
0 & 0.5 & 0\\
0 & 0 & 3
\end{bmatrix},
\qquad
P=\begin{bmatrix}2\\4\\5\end{bmatrix},
```

```math
SP=\begin{bmatrix}4\\2\\15\end{bmatrix}.
```

<a id="3-4-3-por-que-no-es-pose-rigida"></a>

### 3.4.3. Por qué el escalado no forma parte de una pose rígida

En robótica, la pose de un cuerpo rígido debe conservar distancias. Un escalado cambia las dimensiones del cuerpo, por lo que no pertenece a $SE(3)$. Es útil en gráficos, procesamiento de imágenes y transformaciones afines, pero no representa el movimiento físico de un sólido rígido.

**Código del apartado:**

- [04_escalado_3d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/03_transformaciones_3d/04_escalado_3d.py) — El programa aplica matrices diagonales de escalado a un cubo y a un punto 3D. Primero aumenta las tres dimensiones con el mismo factor para mostrar un escalado uniforme. Después utiliza el ejemplo $S=\mathrm{diag}(2,0.5,3)$, donde cada eje cambia de forma independiente y el volumen se multiplica por $\det(S)$. La fase final coloca junto al escalado una copia del cubo sometida únicamente a una rotación, haciendo visible que una rotación rígida conserva las dimensiones mientras el escalado las modifica.

![Resultado del apartado 3.4: escalado en 3D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/03_transformaciones_3d/04_escalado_3d.png)

> La imagen final compara directamente un cubo escalado de forma no uniforme con un cubo únicamente rotado. El primero cambia sus longitudes y volumen; el segundo conserva exactamente sus dimensiones y solo cambia de orientación.

[04_escalado_3d.webm](https://github.com/user-attachments/assets/f876d7f1-3cd5-4edb-b1e7-e4502bedab6c)

> El vídeo parte del cubo original, realiza primero un escalado uniforme y después vuelve a la identidad para aplicar el escalado no uniforme $S=\mathrm{diag}(2,0.5,3)$. Al final compara ese resultado con una rotación rígida para remarcar por qué el escalado no representa la pose de un sólido rígido.

<a id="3-4-4-ideas-importantes"></a>

### 3.4.4. Ideas importantes

- El escalado 3D deforma el espacio modificando uno o varios ejes y, por ello, debe distinguirse de una pose rígida aunque también pueda expresarse matricialmente.
- Para dominar el subapartado conviene relacionar entre sí **Matriz de escalado 3D**, **Ejemplo numérico**, **Por qué el escalado no forma parte de una pose rígida**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="3-4-5-errores-comunes"></a>

### 3.4.5. Errores comunes

- Tratar una deformación como si fuera una pose rígida.
- Interpretar el determinante sin considerar si existe cambio de escala u orientación.

<a id="3-4-6-mini-resumen"></a>

### 3.4.6. Mini resumen

El escalado 3D deforma el espacio modificando uno o varios ejes y, por ello, debe distinguirse de una pose rígida aunque también pueda expresarse matricialmente.

<a id="3-4-7-conexiones-otros-apartados"></a>

### 3.4.7. Conexiones con otros apartados

- [3.3. Propiedades de una matriz de rotación 3D](#3-3-propiedades-de-una-matriz-de-rotacion-3d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [3.5. Composición de rotaciones: intrínsecas y extrínsecas](#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas) — continúa la progresión conceptual a partir de este resultado.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="3-4-8-relaciones-disciplinas"></a>

### 3.4.8. Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las orientaciones 3D describen la pose de eslabones y herramientas.
- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación requieren representaciones coherentes para cerrar lazos de control.

<a id="3-4-9-siguiente-lectura"></a>

### 3.4.9. Siguiente lectura recomendada

Continúa con [3.5. Composición de rotaciones: intrínsecas y extrínsecas](#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas).

<a id="3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas"></a>

## 3.5. Composición de rotaciones: intrínsecas y extrínsecas

Las rotaciones 3D no conmutan y la diferencia entre secuencias intrínsecas y extrínsecas depende de si los giros se realizan respecto a ejes móviles o ejes fijos.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["3.5. Composición de rotaciones: intrínsecas y extrínsecas"]
    A --> N1["3.5.1. Producto de rotaciones"]
    A --> N2["3.5.2. Rotaciones extrínsecas"]
    A --> N3["3.5.3. Rotaciones intrínsecas"]
```


<a id="3-5-1-producto-de-rotaciones"></a>

### 3.5.1. Producto de rotaciones

El producto de dos matrices de rotación vuelve a ser una matriz de rotación. Si primero se aplica $R_1$ y después $R_2$:

```math
R_{total}=R_2R_1.
```

El orden importa porque $SO(3)$ no es conmutativo en general.

<a id="3-5-2-rotaciones-extrinsecas"></a>

### 3.5.2. Rotaciones extrínsecas

En una secuencia extrínseca, las rotaciones se interpretan alrededor de ejes **fijos** del frame de referencia. Por ejemplo, una secuencia fija X-Y-Z aplica giros alrededor de los ejes globales elegidos.

Con vectores columna, es esencial especificar tanto la secuencia nominal como el orden del producto, ya que distintas bibliotecas pueden describir la misma composición con nomenclaturas diferentes.

<a id="3-5-3-rotaciones-intrinsecas"></a>

### 3.5.3. Rotaciones intrínsecas

En una secuencia intrínseca, cada rotación se realiza alrededor de los ejes del frame que ya se ha ido rotando. Una secuencia intrínseca Z-Y-X está estrechamente relacionada con una secuencia extrínseca X-Y-Z leída en sentido inverso.

Esta distinción será imprescindible para entender ángulos de Euler y RPY sin mezclar convenciones.

**Código del apartado:**

- [05_intrinsecas_extrinsecas.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/03_transformaciones_3d/05_intrinsecas_extrinsecas.py) — El programa compara dos frames que parten de la misma orientación y utilizan los mismos ángulos para una secuencia conceptual $X\rightarrow Y\rightarrow Z$. En la secuencia extrínseca cada nueva rotación se realiza alrededor de un eje global fijo y multiplica por la izquierda; en la intrínseca se rota alrededor de los ejes locales que ya se han movido y las nuevas matrices multiplican por la derecha. Los ejes activos permanecen visibles durante cada paso y el programa muestra las matrices resultantes para comprobar que ambas orientaciones finales son distintas.

![Resultado del apartado 3.5: rotaciones intrínsecas y extrínsecas](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/03_transformaciones_3d/05_intrinsecas_extrinsecas.png)

> La imagen final coloca lado a lado los resultados extrínseco e intrínseco obtenidos con los mismos tres ángulos. Los frames y los objetos terminan con orientaciones diferentes porque en un caso los giros se realizan respecto a ejes globales fijos y en el otro respecto a ejes locales móviles.

[05_intrinsecas_extrinsecas.png.webm](https://github.com/user-attachments/assets/f0f735f7-cdaf-4421-99a6-138e68103fb1)

> El vídeo ejecuta simultáneamente las dos secuencias. El primer giro coincide porque los ejes global y local todavía son iguales; a partir de los siguientes giros se observa cómo el eje local se mueve con el frame mientras el eje global permanece fijo, haciendo que las orientaciones finales diverjan.

---

<a id="3-5-4-ideas-importantes"></a>

### 3.5.4. Ideas importantes

- Las rotaciones 3D no conmutan y la diferencia entre secuencias intrínsecas y extrínsecas depende de si los giros se realizan respecto a ejes móviles o ejes fijos.
- Para dominar el subapartado conviene relacionar entre sí **Producto de rotaciones**, **Rotaciones extrínsecas**, **Rotaciones intrínsecas**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="3-5-5-errores-comunes"></a>

### 3.5.5. Errores comunes

- Mezclar convenciones de ejes, signos o secuencias de rotación.
- Suponer que las rotaciones conmutan o ignorar si los ángulos están en grados o radianes.

<a id="3-5-6-mini-resumen"></a>

### 3.5.6. Mini resumen

Las rotaciones 3D no conmutan y la diferencia entre secuencias intrínsecas y extrínsecas depende de si los giros se realizan respecto a ejes móviles o ejes fijos.

<a id="3-5-7-conexiones-otros-apartados"></a>

### 3.5.7. Conexiones con otros apartados

- [3.4. Escalado en 3D](#3-4-escalado-en-3d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — continúa la progresión conceptual a partir de este resultado.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="3-5-8-relaciones-disciplinas"></a>

### 3.5.8. Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las orientaciones 3D describen la pose de eslabones y herramientas.
- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación requieren representaciones coherentes para cerrar lazos de control.

<a id="3-5-9-siguiente-lectura"></a>

### 3.5.9. Siguiente lectura recomendada

Continúa con [3.6. Mini resumen del apartado 3](#sec-3-mini-resumen).

<a id="sec-3-mini-resumen"></a>

## 3.6. Mini resumen del apartado 3

El paso a 3D mantiene traslación y escalado, pero hace más rica la orientación. Las matrices elementales alrededor de X, Y y Z, las propiedades de SO(3) y la diferencia entre rotaciones intrínsecas y extrínsecas preparan el terreno para representar poses reales.

### 3.6.1. Ideas fundamentales

- [3.1. Traslación en 3D](#3-1-traslacion-en-3d) — La traslación 3D extiende directamente la idea 2D mediante un vector de tres componentes y adquiere significado físico cuando se interpreta como desplazamiento entre orígenes de frames.
- [3.2. Rotaciones elementales alrededor de X, Y y Z](#3-2-rotaciones-elementales-alrededor-de-x-y-z) — Las rotaciones elementales alrededor de X, Y y Z se construyen con la regla de la mano derecha y constituyen los bloques básicos para describir orientaciones 3D.
- [3.3. Propiedades de una matriz de rotación 3D](#3-3-propiedades-de-una-matriz-de-rotacion-3d) — Una matriz de rotación válida pertenece a SO(3): es ortogonal, tiene determinante +1 y conserva longitudes, ángulos y orientación.
- [3.4. Escalado en 3D](#3-4-escalado-en-3d) — El escalado 3D deforma el espacio modificando uno o varios ejes y, por ello, debe distinguirse de una pose rígida aunque también pueda expresarse matricialmente.
- [3.5. Composición de rotaciones: intrínsecas y extrínsecas](#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas) — Las rotaciones 3D no conmutan y la diferencia entre secuencias intrínsecas y extrínsecas depende de si los giros se realizan respecto a ejes móviles o ejes fijos.

### 3.6.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="4-de-las-transformaciones-afines-a-las-coordenadas-homogeneas"></a>

# 4. De las transformaciones afines a las coordenadas homogéneas

Este apartado mantiene una de las explicaciones más importantes de la versión original: rotar o escalar puede expresarse como $Ap$, pero trasladar exige una suma. Las coordenadas homogéneas introducen una dimensión extra para representar esa suma dentro de un único producto matricial.

## Bibliografía y enlaces de interés

- [Modern Robotics — Homogeneous Transformation Matrices](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/) — matrices homogéneas para configuración rígida, cambio de frame y desplazamiento.
- [OpenCV — Geometric Transformations of Images](https://docs.opencv.org/4.10.0/dd/d52/tutorial_js_geometric_transformations.html) — transformaciones afines y proyectivas en la práctica.
- [OpenCV — Basic concepts of the homography](https://docs.opencv.org/4.11.0/d9/dab/tutorial_homography.html) — coordenadas homogéneas y homografías aplicadas a visión.

## 🧠 Mapa del apartado 4

```mermaid
flowchart LR
    A["4. De afín a homogéneas"] --> B["4.1. Traslación no lineal"]
    A --> C["4.2. Ap + t"]
    A --> D["4.3. Homogéneas 2D"]
    A --> E["4.4. Homogéneas 3D"]
    A --> F["4.5. Punto y dirección"]
    A --> G["4.6. Normalización e infinito"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-1-por-que-la-traslacion-no-es-lineal" "Ir a 4.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-2-transformacion-afin-p-ap-t" "Ir a 4.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-3-coordenadas-homogeneas-en-2d" "Ir a 4.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-4-coordenadas-homogeneas-en-3d" "Ir a 4.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-5-puntos-direcciones-y-la-coordenada-w" "Ir a 4.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#4-6-normalizacion-homogenea-y-puntos-en-el-infinito" "Ir a 4.6"
```

<a id="4-1-por-que-la-traslacion-no-es-lineal"></a>

## 4.1. Por qué la traslación no es lineal

La traslación no es lineal porque no mantiene fijo el origen; esta observación justifica la necesidad de pasar de transformaciones lineales a transformaciones afines.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.1. Por qué la traslación no es lineal"]
    A --> N1["4.1.1. Prueba con el origen"]
    A --> N2["4.1.2. Ejemplo numérico"]
    A --> N3["4.1.3. Consecuencia algebraica"]
```


<a id="4-1-1-prueba-con-el-origen"></a>

### 4.1.1. Prueba con el origen

Una transformación lineal debe cumplir $f(0)=0$. Para una traslación:

```math
f(p)=p+t.
```

Por tanto:

```math
f(0)=t.
```

Si $t\neq0$, entonces $f(0)\neq0$ y la transformación no es lineal.

<a id="4-1-2-ejemplo-original"></a>

### 4.1.2. Ejemplo numérico

Con

```math
t=\begin{bmatrix}2\\3\end{bmatrix},
```

el origen se transforma en:

```math
\begin{bmatrix}0\\0\end{bmatrix}
+
\begin{bmatrix}2\\3\end{bmatrix}
=
\begin{bmatrix}2\\3\end{bmatrix}.
```

En cambio, para cualquier matriz $A$:

```math
A\begin{bmatrix}0\\0\end{bmatrix}
=
\begin{bmatrix}0\\0\end{bmatrix}.
```

<a id="4-1-3-consecuencia"></a>

### 4.1.3. Consecuencia algebraica

No existe una matriz $2\times2$ capaz de representar una traslación pura de todos los puntos 2D mediante $p'=Ap$. En 3D ocurre exactamente lo mismo con matrices $3\times3$.

**Código del apartado:**

- [01_traslacion_no_lineal.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/01_traslacion_no_lineal.py) — El programa compara directamente una transformación lineal de la forma $p\mapsto Ap$ con una traslación $p\mapsto p+t$. Primero hace girar una figura mediante una matriz $A$ y muestra que, aunque cambien sus puntos y los vectores de la base, el origen sigue cumpliendo $A0=0$. Después aplica el ejemplo $t=[2,3]^T$ y hace visible que el origen se desplaza hasta $t$, demostrando geométricamente por qué una traslación pura no puede representarse con una matriz $2\times2$.

![Resultado del apartado 4.1: por qué la traslación no es lineal](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/01_traslacion_no_lineal.png)

> La imagen final compara los dos comportamientos decisivos: la transformación lineal mantiene fijo el origen, mientras que la traslación lleva $0$ hasta $t=[2,3]^T$. Esa diferencia es suficiente para demostrar que la traslación no es lineal.

[01_traslacion_no_lineal.webm](https://github.com/user-attachments/assets/4d88705d-7bfe-4861-81b3-766da99808c7)

> El vídeo muestra primero cómo una matriz puede rotar una figura sin mover el origen. Después introduce progresivamente la traslación $t=[2,3]^T$ y se observa cómo el origen se desplaza junto con el resto de puntos. La escena final coloca ambos casos juntos para comparar $A0=0$ con $0+t=t$.

<a id="4-1-4-ideas-importantes"></a>

### 4.1.4. Ideas importantes

- La traslación no es lineal porque no mantiene fijo el origen; esta observación justifica la necesidad de pasar de transformaciones lineales a transformaciones afines.
- Para dominar el subapartado conviene relacionar entre sí **Prueba con el origen**, **Ejemplo numérico**, **Consecuencia algebraica**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-1-5-errores-comunes"></a>

### 4.1.5. Errores comunes

- Suponer que cualquier transformación escrita con matrices y sumas es lineal.
- Olvidar que una transformación lineal debe enviar el origen al origen.

<a id="4-1-6-mini-resumen"></a>

### 4.1.6. Mini resumen

La traslación no es lineal porque no mantiene fijo el origen; esta observación justifica la necesidad de pasar de transformaciones lineales a transformaciones afines.

<a id="4-1-7-conexiones-otros-apartados"></a>

### 4.1.7. Conexiones con otros apartados

- [3.5. Composición de rotaciones: intrínsecas y extrínsecas](#3-5-composicion-de-rotaciones-intrinsecas-y-extrinsecas) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.2. Transformación afín: p' = Ap + t](#4-2-transformacion-afin-p-ap-t) — continúa la progresión conceptual a partir de este resultado.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="4-1-8-relaciones-disciplinas"></a>

### 4.1.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-1-9-siguiente-lectura"></a>

### 4.1.9. Siguiente lectura recomendada

Continúa con [4.2. Transformación afín: p' = Ap + t](#4-2-transformacion-afin-p-ap-t).

<a id="4-2-transformacion-afin-p-ap-t"></a>

## 4.2. Transformación afín: p' = Ap + t

Una transformación afín separa una parte lineal A y una traslación t; su composición ya anticipa la estructura que las coordenadas homogéneas condensarán en una sola matriz.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.2. Transformación afín: p' = Ap + t"]
    A --> N1["4.2.1. Forma general"]
    A --> N2["4.2.2. Composición sin coordenadas homogéneas"]
    A --> N3["4.2.3. Qué queremos conseguir"]
```


<a id="4-2-1-forma-general"></a>

### 4.2.1. Forma general

Una transformación afín combina una parte lineal y una traslación:

```math
p'=Ap+t.
```

La matriz $A$ puede incluir rotación, escalado, reflexión o cizallamiento. El vector $t$ desplaza el resultado.

<a id="4-2-2-composicion-sin-homogeneas"></a>

### 4.2.2. Composición sin coordenadas homogéneas

Sean:

```math
p_2=A_1p_1+t_1
```

```math
p_3=A_2p_2+t_2.
```

Sustituyendo:

```math
p_3=A_2A_1p_1+A_2t_1+t_2.
```

Por tanto:

```math
A_3=A_2A_1,
\qquad
t_3=A_2t_1+t_2.
```

Se puede componer, pero hay que transportar por separado una matriz y un vector.

<a id="4-2-3-objetivo-homogeneo"></a>

### 4.2.3. Qué queremos conseguir

Buscamos una representación en la que una transformación completa se escriba como:

```math
\tilde p'=H\tilde p
```

sin una suma externa. Así la composición volverá a ser simplemente un producto de matrices.

**Código del apartado:**

- [02_transformacion_afin.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/02_transformacion_afin.py) — El programa aplica dos transformaciones afines consecutivas, cada una descrita mediante su pareja $(A,t)$. Primero muestra $p_2=A_1p_1+t_1$ y después $p_3=A_2p_2+t_2$. Finalmente calcula $A_3=A_2A_1$ y $t_3=A_2t_1+t_2$ y comprueba que aplicar la transformación compuesta $A_3p_1+t_3$ produce exactamente el mismo resultado que aplicar las dos transformaciones secuencialmente. El objetivo es hacer visible que la composición funciona, pero obliga a seguir transportando por separado una matriz y un vector.

![Resultado del apartado 4.2: composición de transformaciones afines](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/02_transformacion_afin.png)

> La imagen final superpone el resultado obtenido mediante las dos transformaciones sucesivas y el obtenido mediante la pareja compuesta $(A_3,t_3)$. Ambos coinciden, pero la representación sigue necesitando dos objetos distintos: la matriz $A_3$ y el vector $t_3$.

[02_transformacion_afin.webm](https://github.com/user-attachments/assets/a612c01e-2d26-4b2a-b40e-253def7faa9f)

> El vídeo muestra la primera transformación afín, después la segunda y finalmente la sustitución algebraica que conduce a $A_3=A_2A_1$ y $t_3=A_2t_1+t_2$. La animación termina superponiendo el resultado secuencial y el compuesto para comprobar que son equivalentes y motivar la búsqueda de una única matriz homogénea.

<a id="4-2-4-ideas-importantes"></a>

### 4.2.4. Ideas importantes

- Una transformación afín separa una parte lineal A y una traslación t; su composición ya anticipa la estructura que las coordenadas homogéneas condensarán en una sola matriz.
- Para dominar el subapartado conviene relacionar entre sí **Forma general**, **Composición sin coordenadas homogéneas**, **Qué queremos conseguir**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-2-5-errores-comunes"></a>

### 4.2.5. Errores comunes

- Elegir una familia con más grados de libertad de los necesarios y perder restricciones geométricas útiles.
- Confundir una transformación de imagen afín/proyectiva con un movimiento rígido 3D.

<a id="4-2-6-mini-resumen"></a>

### 4.2.6. Mini resumen

Una transformación afín separa una parte lineal A y una traslación t; su composición ya anticipa la estructura que las coordenadas homogéneas condensarán en una sola matriz.

<a id="4-2-7-conexiones-otros-apartados"></a>

### 4.2.7. Conexiones con otros apartados

- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — continúa la progresión conceptual a partir de este resultado.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="4-2-8-relaciones-disciplinas"></a>

### 4.2.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-2-9-siguiente-lectura"></a>

### 4.2.9. Siguiente lectura recomendada

Continúa con [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d).

<a id="4-3-coordenadas-homogeneas-en-2d"></a>

## 4.3. Coordenadas homogéneas en 2D

Las coordenadas homogéneas 2D añaden una tercera coordenada para representar transformaciones afines mediante multiplicación matricial y preparar el paso a geometría proyectiva.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.3. Coordenadas homogéneas en 2D"]
    A --> N1["4.3.1. Añadir una coordenada"]
    A --> N2["4.3.2. Equivalencia por escala"]
    A --> N3["4.3.3. Matriz afín homogénea 2D"]
```


<a id="4-3-1-anadir-una-coordenada"></a>

### 4.3.1. Añadir una coordenada

Un punto cartesiano 2D:

```math
p=\begin{bmatrix}x\\y\end{bmatrix}
```

se representa habitualmente como:

```math
\tilde p=\begin{bmatrix}x\\y\\1\end{bmatrix}.
```

La dimensión adicional no significa que el plano se haya convertido físicamente en un espacio 3D. Es una herramienta algebraica para representar transformaciones afines y proyectivas.

<a id="4-3-2-equivalencia-por-escala"></a>

### 4.3.2. Equivalencia por escala

En coordenadas homogéneas:

```math
\begin{bmatrix}x\\y\\1\end{bmatrix}
\equiv
\begin{bmatrix}\lambda x\\\lambda y\\\lambda\end{bmatrix},
\qquad \lambda\neq0.
```

Por ejemplo:

```math
\begin{bmatrix}2\\3\\1\end{bmatrix}
\equiv
\begin{bmatrix}4\\6\\2\end{bmatrix}
\equiv
\begin{bmatrix}10\\15\\5\end{bmatrix}.
```

<a id="4-3-3-matriz-afin-homogenea"></a>

### 4.3.3. Matriz afín homogénea 2D

Una transformación $p'=Ap+t$ se escribe:

```math
\begin{bmatrix}
x'\\y'\\1
\end{bmatrix}
=
\begin{bmatrix}
a & b & t_x\\
c & d & t_y\\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x\\y\\1
\end{bmatrix}.
```

La última componente igual a $1$ hace que $t_x$ y $t_y$ entren en la multiplicación.

**Código del apartado:**

- [03_coordenadas_homogeneas_2d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/03_coordenadas_homogeneas_2d.py) — El programa introduce primero la representación $[x,y,1]^T$ y utiliza el punto $[2,3]^T$ para mostrar que $[2,3,1]^T$, $[4,6,2]^T$ y $[10,15,5]^T$ representan el mismo punto tras normalizar. Después construye una transformación con una rotación de $35^\circ$ y una traslación $t=[2,-1]^T$, comparando en todo momento el cálculo cartesiano $Ap+t$ con el producto homogéneo $H\tilde p$. El estado final muestra la estructura de la matriz $3\times3$: bloque $A$, columna de traslación $t$ y última fila $[0,0,1]$.

![Resultado del apartado 4.3: coordenadas homogéneas en 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/03_coordenadas_homogeneas_2d.png)

> La imagen final muestra la transformación completa ya agrupada en una matriz homogénea $H$. Se distinguen la parte lineal $A$, la traslación $t$ y la última fila, y se comprueba que $H\tilde p$ produce el mismo punto que $Ap+t$.

[03_coordenadas_homogeneas_2d.webm](https://github.com/user-attachments/assets/633df686-dbbb-4e1a-b371-14c6e3d5857f)

> El vídeo comienza añadiendo $w=1$ a un punto 2D y mostrando varias representaciones homogéneas equivalentes. Después aparecen progresivamente la parte lineal y la traslación dentro de $H$, mientras se comparan $Ap+t$ y $H\tilde p$. Al final ambos cálculos coinciden exactamente.

<a id="4-3-4-ideas-importantes"></a>

### 4.3.4. Ideas importantes

- Las coordenadas homogéneas 2D añaden una tercera coordenada para representar transformaciones afines mediante multiplicación matricial y preparar el paso a geometría proyectiva.
- Para dominar el subapartado conviene relacionar entre sí **Añadir una coordenada**, **Equivalencia por escala**, **Matriz afín homogénea 2D**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-3-5-errores-comunes"></a>

### 4.3.5. Errores comunes

- Multiplicar en el orden intuitivo de lectura sin respetar que, con vectores columna, la derecha actúa primero.
- Suponer conmutatividad y cambiar el orden de dos transformaciones sin comprobar el significado geométrico.

<a id="4-3-6-mini-resumen"></a>

### 4.3.6. Mini resumen

Las coordenadas homogéneas 2D añaden una tercera coordenada para representar transformaciones afines mediante multiplicación matricial y preparar el paso a geometría proyectiva.

<a id="4-3-7-conexiones-otros-apartados"></a>

### 4.3.7. Conexiones con otros apartados

- [4.2. Transformación afín: p' = Ap + t](#4-2-transformacion-afin-p-ap-t) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.4. Coordenadas homogéneas en 3D](#4-4-coordenadas-homogeneas-en-3d) — continúa la progresión conceptual a partir de este resultado.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="4-3-8-relaciones-disciplinas"></a>

### 4.3.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-3-9-siguiente-lectura"></a>

### 4.3.9. Siguiente lectura recomendada

Continúa con [4.4. Coordenadas homogéneas en 3D](#4-4-coordenadas-homogeneas-en-3d).

<a id="4-4-coordenadas-homogeneas-en-3d"></a>

## 4.4. Coordenadas homogéneas en 3D

En 3D, las coordenadas homogéneas permiten reunir rotación, transformación lineal y traslación en matrices 4×4, base de la representación de pose en robótica.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.4. Coordenadas homogéneas en 3D"]
    A --> N1["4.4.1. Punto homogéneo 3D"]
    A --> N2["4.4.2. Transformación afín 3D como matriz 4×4"]
    A --> N3["4.4.3. Ejemplo: rotación + traslación"]
```


<a id="4-4-1-punto-homogeneo-3d"></a>

### 4.4.1. Punto homogéneo 3D

```math
P=\begin{bmatrix}X\\Y\\Z\end{bmatrix}
\quad\longrightarrow\quad
\tilde P=\begin{bmatrix}X\\Y\\Z\\1\end{bmatrix}.
```

Más generalmente:

```math
\begin{bmatrix}
\lambda X\\\lambda Y\\\lambda Z\\\lambda
\end{bmatrix}
```

representa el mismo punto para $\lambda\neq0$.

<a id="4-4-2-matriz-4x4"></a>

### 4.4.2. Transformación afín 3D como matriz 4×4

```math
H=
\begin{bmatrix}
A & t\\
0_{1\times3} & 1
\end{bmatrix}
```

con $A\in\mathbb{R}^{3\times3}$ y $t\in\mathbb{R}^3$. Cuando $A$ es específicamente una matriz de rotación $R\in SO(3)$, la matriz representa una transformación rígida y pertenece a $SE(3)$.

<a id="4-4-3-ejemplo-rotacion-traslacion"></a>

### 4.4.3. Ejemplo: rotación + traslación

Tomemos una rotación activa de $90^\circ$ alrededor de Z y una traslación:

```math
R_z(90^\circ)=
\begin{bmatrix}
0 & -1 & 0\\
1 & 0 & 0\\
0 & 0 & 1
\end{bmatrix},
\qquad
t=\begin{bmatrix}4\\0\\-1\end{bmatrix}.
```

La transformación homogénea es:

```math
T=
\begin{bmatrix}
0 & -1 & 0 & 4\\
1 & 0 & 0 & 0\\
0 & 0 & 1 & -1\\
0 & 0 & 0 & 1
\end{bmatrix}.
```

Para $P=[1,2,3]^T$:

```math
\tilde P'=
T\begin{bmatrix}1\\2\\3\\1\end{bmatrix}
=
\begin{bmatrix}2\\1\\2\\1\end{bmatrix}.
```

**Código del apartado:**

- [04_coordenadas_homogeneas_3d.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/04_coordenadas_homogeneas_3d.py) — El programa reproduce exactamente el ejemplo numérico de este subapartado. Parte de $P=[1,2,3]^T$, aplica una rotación activa $R_z(90^\circ)$ para obtener $[-2,1,3]^T$ y después suma $t=[4,0,-1]^T$ hasta llegar a $[2,1,2]^T$. Finalmente construye la matriz homogénea $4\times4$ completa y verifica que multiplicar directamente $T\tilde P$ produce el mismo resultado que realizar rotación y traslación de forma secuencial.

![Resultado del apartado 4.4: coordenadas homogéneas en 3D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/04_coordenadas_homogeneas_3d.png)

> La imagen final muestra el frame resultante y el punto transformado junto con la matriz homogénea $T$. El resultado $[2,1,2,1]^T$ coincide con el obtenido aplicando primero $R_z(90^\circ)$ y después la traslación.

[04_coordenadas_homogeneas_3d.webm](https://github.com/user-attachments/assets/c6c3847a-25ac-4a25-b02a-2b73cee3e9c8)

> El vídeo parte del punto $P=[1,2,3]^T$, realiza primero la rotación de $90^\circ$ alrededor de $Z$ y después desplaza el frame y el punto mediante $t=[4,0,-1]^T$. La última fase compara esa secuencia con la aplicación directa de la matriz homogénea $4\times4$, mostrando que ambos procedimientos conducen al mismo resultado.

<a id="4-4-4-ideas-importantes"></a>

### 4.4.4. Ideas importantes

- En 3D, las coordenadas homogéneas permiten reunir rotación, transformación lineal y traslación en matrices 4×4, base de la representación de pose en robótica.
- Para dominar el subapartado conviene relacionar entre sí **Punto homogéneo 3D**, **Transformación afín 3D como matriz 4×4**, **Ejemplo: rotación + traslación**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-4-5-errores-comunes"></a>

### 4.4.5. Errores comunes

- Multiplicar en el orden intuitivo de lectura sin respetar que, con vectores columna, la derecha actúa primero.
- Suponer conmutatividad y cambiar el orden de dos transformaciones sin comprobar el significado geométrico.

<a id="4-4-6-mini-resumen"></a>

### 4.4.6. Mini resumen

En 3D, las coordenadas homogéneas permiten reunir rotación, transformación lineal y traslación en matrices 4×4, base de la representación de pose en robótica.

<a id="4-4-7-conexiones-otros-apartados"></a>

### 4.4.7. Conexiones con otros apartados

- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.5. Puntos, direcciones y la coordenada w](#4-5-puntos-direcciones-y-la-coordenada-w) — continúa la progresión conceptual a partir de este resultado.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="4-4-8-relaciones-disciplinas"></a>

### 4.4.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-4-9-siguiente-lectura"></a>

### 4.4.9. Siguiente lectura recomendada

Continúa con [4.5. Puntos, direcciones y la coordenada w](#4-5-puntos-direcciones-y-la-coordenada-w).

<a id="4-5-puntos-direcciones-y-la-coordenada-w"></a>

## 4.5. Puntos, direcciones y la coordenada w

La coordenada homogénea w distingue posiciones finitas de direcciones: w=1 hace que una traslación afecte al punto y w=0 evita que afecte a una dirección.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.5. Puntos, direcciones y la coordenada w"]
    A --> N1["4.5.1. Puntos finitos: w = 1"]
    A --> N2["4.5.2. Direcciones: w = 0"]
    A --> N3["4.5.3. Interpretación física"]
```


<a id="4-5-1-w-igual-1"></a>

### 4.5.1. Puntos finitos: w = 1

Usar $w=1$ es una normalización cómoda para puntos finitos:

```math
\tilde p=\begin{bmatrix}x\\y\\1\end{bmatrix},
\qquad
\tilde P=\begin{bmatrix}X\\Y\\Z\\1\end{bmatrix}.
```

Una traslación actúa sobre ellos porque los términos de traslación se multiplican por $1$.

<a id="4-5-2-w-igual-0"></a>

### 4.5.2. Direcciones: w = 0

Una dirección puede escribirse:

```math
\tilde v=\begin{bmatrix}v_x\\v_y\\0\end{bmatrix}
```

o en 3D:

```math
\tilde v=\begin{bmatrix}v_x\\v_y\\v_z\\0\end{bmatrix}.
```

Para una transformación rígida:

```math
T=
\begin{bmatrix}R&t\\0&1\end{bmatrix},
```

```math
T\begin{bmatrix}v\\0\end{bmatrix}
=
\begin{bmatrix}Rv\\0\end{bmatrix}.
```

La traslación desaparece, como debe ocurrir con una dirección.

<a id="4-5-3-interpretacion-fisica"></a>

### 4.5.3. Interpretación física

Esta distinción es útil para normales, velocidades lineales idealizadas, rayos y direcciones de sensores. Un punto tiene ubicación; una dirección no depende de dónde esté el origen.

**Código del apartado:**

- [05_puntos_direcciones_w.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/05_puntos_direcciones_w.py) — El programa aplica la misma transformación homogénea a un punto codificado como $[p,1]^T$ y a una dirección codificada como $[v,0]^T$. Primero hace crecer únicamente la traslación y muestra que el punto se desplaza mientras la dirección permanece inalterada. Después añade progresivamente una rotación alrededor de $Z$: ambos objetos rotan, pero solo el punto conserva además el término de traslación. El resultado final compara explícitamente $T[p,1]^T=[Rp+t,1]^T$ con $T[v,0]^T=[Rv,0]^T$.

![Resultado del apartado 4.5: puntos, direcciones y coordenada w](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/05_puntos_direcciones_w.png)

> La imagen final permite distinguir el comportamiento de $w=1$ y $w=0$ bajo una misma matriz $T$: el punto queda afectado por rotación y traslación, mientras que la dirección únicamente queda afectada por la rotación.

[05_puntos_direcciones_w.webm](https://github.com/user-attachments/assets/4279b1a3-3478-4c71-9ea0-56c707ff90d2)

> El vídeo comienza comparando las representaciones $[p,1]^T$ y $[v,0]^T$. Al introducir la traslación solo se mueve el punto; después, al añadir la rotación, tanto el punto como la dirección cambian de orientación. La fase final muestra numéricamente que el término $t$ desaparece cuando $w=0$.

<a id="4-5-4-ideas-importantes"></a>

### 4.5.4. Ideas importantes

- La coordenada homogénea w distingue posiciones finitas de direcciones: w=1 hace que una traslación afecte al punto y w=0 evita que afecte a una dirección.
- Para dominar el subapartado conviene relacionar entre sí **Puntos finitos: w = 1**, **Direcciones: w = 0**, **Interpretación física**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-5-5-errores-comunes"></a>

### 4.5.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="4-5-6-mini-resumen"></a>

### 4.5.6. Mini resumen

La coordenada homogénea w distingue posiciones finitas de direcciones: w=1 hace que una traslación afecte al punto y w=0 evita que afecte a una dirección.

<a id="4-5-7-conexiones-otros-apartados"></a>

### 4.5.7. Conexiones con otros apartados

- [4.4. Coordenadas homogéneas en 3D](#4-4-coordenadas-homogeneas-en-3d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [4.6. Normalización homogénea y puntos en el infinito](#4-6-normalizacion-homogenea-y-puntos-en-el-infinito) — continúa la progresión conceptual a partir de este resultado.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="4-5-8-relaciones-disciplinas"></a>

### 4.5.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-5-9-siguiente-lectura"></a>

### 4.5.9. Siguiente lectura recomendada

Continúa con [4.6. Normalización homogénea y puntos en el infinito](#4-6-normalizacion-homogenea-y-puntos-en-el-infinito).

<a id="4-6-normalizacion-homogenea-y-puntos-en-el-infinito"></a>

## 4.6. Normalización homogénea y puntos en el infinito

La normalización homogénea recupera coordenadas cartesianas cuando w es no nulo y la situación w=0 introduce naturalmente puntos o direcciones en el infinito de la geometría proyectiva.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["4.6. Normalización homogénea y puntos en el infinito"]
    A --> N1["4.6.1. Volver a coordenadas cartesianas"]
    A --> N2["4.6.2. Qué ocurre cuando w = 0"]
    A --> N3["4.6.3. Puente hacia las homografías"]
```


<a id="4-6-1-volver-a-cartesianas"></a>

### 4.6.1. Volver a coordenadas cartesianas

Si un punto 2D homogéneo es:

```math
\tilde p=\begin{bmatrix}a\\b\\c\end{bmatrix},
\qquad c\neq0,
```

su representación cartesiana es:

```math
p=\begin{bmatrix}a/c\\b/c\end{bmatrix}.
```

En 3D se divide análogamente entre la cuarta coordenada.

<a id="4-6-2-punto-en-infinito"></a>

### 4.6.2. Qué ocurre cuando w = 0

Cuando la última coordenada es cero no se puede normalizar a un punto cartesiano finito. En geometría proyectiva se interpreta como un punto en el infinito, asociado a una dirección.

Esto explica por qué las coordenadas homogéneas son más generales que una simple técnica para introducir traslaciones: también permiten modelar relaciones proyectivas y perspectiva.

<a id="4-6-3-puente-homografias"></a>

### 4.6.3. Puente hacia las homografías

En una transformación afín normalizada, la última fila 2D suele ser $[0,0,1]$, por lo que $w'=1$. En una homografía general, $w'$ puede depender de $x$ e $y$, y la división final produce el efecto de perspectiva. Se desarrollará en el apartado 8.

**Código del apartado:**

- [06_normalizacion_infinito.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/04_coordenadas_homogeneas/06_normalizacion_infinito.py) — El programa comienza con el punto $[2,3]^T$ y muestra distintas representaciones homogéneas obtenidas al multiplicar por un escalar, comprobando que todas regresan al mismo punto al dividir entre $w$. Después mantiene las componentes homogéneas $[2,3]$ y reduce progresivamente $w$, por lo que el punto cartesiano $[2/w,3/w]^T$ se aleja cada vez más siguiendo una dirección fija. Finalmente establece $w=0$, donde ya no es posible normalizar y la representación $[2,3,0]^T$ pasa a interpretarse como una dirección o punto en el infinito.

![Resultado del apartado 4.6: normalización homogénea y punto en el infinito](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/04_coordenadas_homogeneas/06_normalizacion_infinito.png)

> La imagen final representa la dirección asociada a $[2,3,0]^T$. Resume la transición conceptual entre un punto finito con $w\neq0$, que puede normalizarse, y un elemento con $w=0$, que no corresponde a ninguna posición cartesiana finita.

[06_normalizacion_infinito.webm](https://github.com/user-attachments/assets/b0df9a92-028e-408e-a2c1-c86fcae3b66e)

> El vídeo muestra primero varias representaciones homogéneas equivalentes del punto $[2,3]^T$. A continuación $w$ disminuye y el punto cartesiano se desplaza cada vez más lejos en la misma dirección. Al llegar a $w=0$ desaparece la posibilidad de dividir y la representación se interpreta como un punto en el infinito, enlazando con las homografías del apartado 8.

---

<a id="4-6-4-ideas-importantes"></a>

### 4.6.4. Ideas importantes

- La normalización homogénea recupera coordenadas cartesianas cuando w es no nulo y la situación w=0 introduce naturalmente puntos o direcciones en el infinito de la geometría proyectiva.
- Para dominar el subapartado conviene relacionar entre sí **Volver a coordenadas cartesianas**, **Qué ocurre cuando w = 0**, **Puente hacia las homografías**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="4-6-5-errores-comunes"></a>

### 4.6.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="4-6-6-mini-resumen"></a>

### 4.6.6. Mini resumen

La normalización homogénea recupera coordenadas cartesianas cuando w es no nulo y la situación w=0 introduce naturalmente puntos o direcciones en el infinito de la geometría proyectiva.

<a id="4-6-7-conexiones-otros-apartados"></a>

### 4.6.7. Conexiones con otros apartados

- [4.5. Puntos, direcciones y la coordenada w](#4-5-puntos-direcciones-y-la-coordenada-w) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — continúa la progresión conceptual a partir de este resultado.

<a id="4-6-8-relaciones-disciplinas"></a>

### 4.6.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las coordenadas homogéneas son esenciales en proyección, calibración y homografías.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — las matrices 4×4 permiten encadenar poses rígidas de forma uniforme.

<a id="4-6-9-siguiente-lectura"></a>

### 4.6.9. Siguiente lectura recomendada

Continúa con [4.7. Mini resumen del apartado 4](#sec-4-mini-resumen).

<a id="sec-4-mini-resumen"></a>

## 4.7. Mini resumen del apartado 4

Las coordenadas homogéneas resuelven la limitación de la traslación al convertir transformaciones afines en productos matriciales. La coordenada w permite distinguir puntos y direcciones y abre el camino hacia matrices homogéneas de pose y geometría proyectiva.

### 4.7.1. Ideas fundamentales

- [4.1. Por qué la traslación no es lineal](#4-1-por-que-la-traslacion-no-es-lineal) — La traslación no es lineal porque no mantiene fijo el origen; esta observación justifica la necesidad de pasar de transformaciones lineales a transformaciones afines.
- [4.2. Transformación afín: p' = Ap + t](#4-2-transformacion-afin-p-ap-t) — Una transformación afín separa una parte lineal A y una traslación t; su composición ya anticipa la estructura que las coordenadas homogéneas condensarán en una sola matriz.
- [4.3. Coordenadas homogéneas en 2D](#4-3-coordenadas-homogeneas-en-2d) — Las coordenadas homogéneas 2D añaden una tercera coordenada para representar transformaciones afines mediante multiplicación matricial y preparar el paso a geometría proyectiva.
- [4.4. Coordenadas homogéneas en 3D](#4-4-coordenadas-homogeneas-en-3d) — En 3D, las coordenadas homogéneas permiten reunir rotación, transformación lineal y traslación en matrices 4×4, base de la representación de pose en robótica.
- [4.5. Puntos, direcciones y la coordenada w](#4-5-puntos-direcciones-y-la-coordenada-w) — La coordenada homogénea w distingue posiciones finitas de direcciones: w=1 hace que una traslación afecte al punto y w=0 evita que afecte a una dirección.
- [4.6. Normalización homogénea y puntos en el infinito](#4-6-normalizacion-homogenea-y-puntos-en-el-infinito) — La normalización homogénea recupera coordenadas cartesianas cuando w es no nulo y la situación w=0 introduce naturalmente puntos o direcciones en el infinito de la geometría proyectiva.

### 4.7.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

<a id="5-matrices-homogeneas-sistemas-de-referencia-y-pose"></a>

# 5. Matrices homogéneas, sistemas de referencia y pose

Hasta aquí hemos utilizado matrices para transformar coordenadas. En robótica aparece una interpretación todavía más importante: una matriz homogénea puede describir **la pose de un sistema de referencia respecto a otro**. Este apartado conecta directamente la geometría con la forma en que se organizan los frames de un robot.

## Bibliografía y enlaces de interés

- [Modern Robotics — Rotation Matrices, Part 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-1-rotation-matrices-part-2-of-2/) — usos de una matriz de rotación como orientación, cambio de referencia y operador de rotación.
- [Modern Robotics — Homogeneous Transformation Matrices](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/) — pose rígida, cambio de frame y desplazamiento mediante matrices $4\times4$.
- [Joan Solà, Jérémie Deray y Dinesh Atchuthan — A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) — notación y operaciones sobre $SO(3)$ y $SE(3)$ usadas en robótica.

## 🧠 Mapa del apartado 5

```mermaid
flowchart LR
    A["5. Frames y pose"] --> B["5.1. Estructura homogénea"]
    A --> C["5.2. Qué es un frame"]
    A --> D["5.3. Notación entre frames"]
    A --> E["5.4. Activa vs pasiva"]
    A --> F["5.5. Pose"]
    A --> G["5.6. Leer una matriz"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-1-estructura-de-una-matriz-homogenea-2d-y-3d" "Ir a 5.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-2-que-es-un-sistema-de-referencia-o-frame" "Ir a 5.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-3-notacion-de-transformaciones-entre-frames" "Ir a 5.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas" "Ir a 5.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-5-pose-posicion-y-orientacion-en-una-sola-matriz" "Ir a 5.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#5-6-como-leer-geometricamente-una-matriz-homogenea" "Ir a 5.6"
```

<a id="5-1-estructura-de-una-matriz-homogenea-2d-y-3d"></a>

## 5.1. Estructura de una matriz homogénea 2D y 3D

Una matriz homogénea rígida separa orientación y traslación en una estructura de bloques que permite transformar puntos y representar la pose relativa entre frames.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.1. Estructura de una matriz homogénea 2D y 3D"]
    A --> N1["5.1.1. Estructura en 2D"]
    A --> N2["5.1.2. Estructura en 3D"]
    A --> N3["5.1.3. Aplicación a un punto"]
```


<a id="5-1-1-estructura-2d"></a>

### 5.1.1. Estructura en 2D

Para una transformación rígida 2D:

```math
{}^{A}T_{B}=
\begin{bmatrix}
{}^{A}R_{B} & {}^{A}t_{B}\\
0_{1\times2} & 1
\end{bmatrix}
=
\begin{bmatrix}
r_{11} & r_{12} & t_x\\
r_{21} & r_{22} & t_y\\
0 & 0 & 1
\end{bmatrix}.
```

El bloque $R$ contiene orientación y $t$ contiene la posición del origen de `{B}` expresada en `{A}`.

<a id="5-1-2-estructura-3d"></a>

### 5.1.2. Estructura en 3D

En 3D:

```math
{}^{A}T_{B}=
\begin{bmatrix}
{}^{A}R_{B} & {}^{A}t_{B}\\
0_{1\times3} & 1
\end{bmatrix}
\in\mathbb{R}^{4\times4}.
```

Escrita completamente:

```math
{}^{A}T_{B}=
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & t_x\\
r_{21} & r_{22} & r_{23} & t_y\\
r_{31} & r_{32} & r_{33} & t_z\\
0 & 0 & 0 & 1
\end{bmatrix}.
```

Si $R\in SO(3)$, esta matriz representa un movimiento rígido y pertenece a $SE(3)$.

<a id="5-1-3-aplicacion-a-un-punto"></a>

### 5.1.3. Aplicación a un punto

Para un punto expresado en `{B}`:

```math
{}^{B}\tilde p=
\begin{bmatrix}
{}^{B}p\\1
\end{bmatrix},
```

la misma posición física expresada en `{A}` es:

```math
{}^{A}\tilde p
=
{}^{A}T_{B}\;{}^{B}\tilde p.
```

Al desarrollar el bloque superior:

```math
{}^{A}p
=
{}^{A}R_{B}\;{}^{B}p
+
{}^{A}t_{B}.
```

Esta ecuación es una de las expresiones centrales de toda la hoja.

**Código del apartado:**

- [01_estructura_matriz_homogenea.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/01_estructura_matriz_homogenea.py) — El programa construye primero una transformación homogénea 2D y después extiende la misma idea a 3D. En ambos casos separa conceptualmente el bloque de rotación $R$, el vector de traslación $t$ y la fila homogénea, y aplica la transformación a un punto expresado en el frame {B}. La animación termina verificando visual y numéricamente la ecuación central ${}^{A}p={}^{A}R_{B}\,{}^{B}p+{}^{A}t_{B}$ dentro de una única matriz homogénea.

![Resultado del apartado 5.1: estructura de una matriz homogénea](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/01_estructura_matriz_homogenea.png)

> La imagen final muestra los frames {A} y {B}, el vector de traslación y el punto transformado junto a la matriz $4\times4$. Permite identificar directamente dónde se encuentran el bloque $R$, la columna $t$ y la fila homogénea.

[01_estructura_matriz_homogenea.webm](https://github.com/user-attachments/assets/cafb400c-2e09-4e94-a776-f357ff22ea05)

> El vídeo comienza con la estructura homogénea $3\times3$ en 2D y muestra cómo orientación y posición quedan agrupadas en una sola matriz. Después extiende la construcción a 3D hasta obtener una matriz $4\times4$, mientras se transforma un punto de {B} hacia {A} y se comprueba que el bloque superior reproduce $Rp+t$.

<a id="5-1-4-ideas-importantes"></a>

### 5.1.4. Ideas importantes

- Una matriz homogénea rígida separa orientación y traslación en una estructura de bloques que permite transformar puntos y representar la pose relativa entre frames.
- Para dominar el subapartado conviene relacionar entre sí **Estructura en 2D**, **Estructura en 3D**, **Aplicación a un punto**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-1-5-errores-comunes"></a>

### 5.1.5. Errores comunes

- Olvidar el papel de la coordenada w al distinguir puntos y direcciones.
- Normalizar automáticamente un vector homogéneo sin comprobar si w es cero o si se trata de una dirección.

<a id="5-1-6-mini-resumen"></a>

### 5.1.6. Mini resumen

Una matriz homogénea rígida separa orientación y traslación en una estructura de bloques que permite transformar puntos y representar la pose relativa entre frames.

<a id="5-1-7-conexiones-otros-apartados"></a>

### 5.1.7. Conexiones con otros apartados

- [4.6. Normalización homogénea y puntos en el infinito](#4-6-normalizacion-homogenea-y-puntos-en-el-infinito) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.2. Qué es un sistema de referencia o frame](#5-2-que-es-un-sistema-de-referencia-o-frame) — continúa la progresión conceptual a partir de este resultado.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="5-1-8-relaciones-disciplinas"></a>

### 5.1.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-1-9-siguiente-lectura"></a>

### 5.1.9. Siguiente lectura recomendada

Continúa con [5.2. Qué es un sistema de referencia o frame](#5-2-que-es-un-sistema-de-referencia-o-frame).

<a id="5-2-que-es-un-sistema-de-referencia-o-frame"></a>

## 5.2. Qué es un sistema de referencia o frame

Un frame combina un origen y una orientación; un mismo objeto físico puede tener coordenadas diferentes en frames distintos sin que el objeto haya cambiado.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.2. Qué es un sistema de referencia o frame"]
    A --> N1["5.2.1. Un frame es un origen y una orientación"]
    A --> N2["5.2.2. El mismo punto tiene distintas coordenadas"]
    A --> N3["5.2.3. Frames habituales en un robot"]
```


<a id="5-2-1-origen-y-ejes"></a>

### 5.2.1. Un frame es un origen y una orientación

Un frame cartesiano 3D está definido por:

- un origen;
- un eje $x$;
- un eje $y$;
- un eje $z$ compatible con la regla de la mano derecha.

Para describir un frame `{B}` respecto a `{A}` necesitamos saber dónde está su origen y cómo están orientados sus ejes.

<a id="5-2-2-mismo-punto-distintas-coordenadas"></a>

### 5.2.2. El mismo punto tiene distintas coordenadas

Supongamos un objeto físico $P$. Podemos medirlo desde un frame `world` o desde un frame `camera`. El objeto no cambia de posición por escribir números distintos; lo que cambia es la referencia desde la que expresamos su posición.

Por ejemplo:

```math
{}^{world}p
\neq
{}^{camera}p
```

puede ser perfectamente cierto aunque ambos vectores describan el mismo punto físico.

<a id="5-2-3-frames-en-un-robot"></a>

### 5.2.3. Frames habituales en un robot

Un robot móvil puede contener frames como:

```text
map
 └── odom
      └── base_link
           ├── laser_frame
           └── camera_link
```

Cada uno existe porque ciertos datos son más naturales en una referencia concreta. Un láser mide puntos en su propio frame; un planificador quiere posiciones en `map`; la odometría suele relacionar `odom` con `base_link`.

**Código del apartado:**

- [02_sistemas_referencia_frames.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/02_sistemas_referencia_frames.py) — El programa representa una jerarquía formada por `map`, `odom`, `base_link`, `camera` y `laser`. Durante el movimiento del robot, `base_link` cambia su pose respecto a `odom`, mientras que los frames de cámara y láser conservan su montaje relativo y se desplazan solidarios con el robot. Además mantiene fijo un mismo punto físico $P$ y calcula sus coordenadas respecto a `map`, `base_link` y `camera`, mostrando que los números cambian aunque el punto real sea el mismo.

![Resultado del apartado 5.2: sistemas de referencia de un robot](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/02_sistemas_referencia_frames.png)

> La imagen muestra simultáneamente los frames globales y los frames unidos al robot. También aparece un mismo punto físico expresado desde distintas referencias, reforzando que un frame define el origen y la orientación utilizados para asignar coordenadas.

[02_sistemas_referencia_frames.webm](https://github.com/user-attachments/assets/32d02a07-e71b-44fc-833e-596a05ee0783)

> El vídeo muestra cómo `base_link` se desplaza respecto a `odom` y cómo `camera` y `laser` viajan con el robot sin cambiar su montaje relativo. `map` y `odom` permanecen como referencias globales de la escena, mientras el panel numérico muestra las diferentes coordenadas del mismo punto físico según el frame utilizado.

<a id="5-2-4-ideas-importantes"></a>

### 5.2.4. Ideas importantes

- Un frame combina un origen y una orientación; un mismo objeto físico puede tener coordenadas diferentes en frames distintos sin que el objeto haya cambiado.
- Para dominar el subapartado conviene relacionar entre sí **Un frame es un origen y una orientación**, **El mismo punto tiene distintas coordenadas**, **Frames habituales en un robot**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-2-5-errores-comunes"></a>

### 5.2.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="5-2-6-mini-resumen"></a>

### 5.2.6. Mini resumen

Un frame combina un origen y una orientación; un mismo objeto físico puede tener coordenadas diferentes en frames distintos sin que el objeto haya cambiado.

<a id="5-2-7-conexiones-otros-apartados"></a>

### 5.2.7. Conexiones con otros apartados

- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — continúa la progresión conceptual a partir de este resultado.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="5-2-8-relaciones-disciplinas"></a>

### 5.2.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-2-9-siguiente-lectura"></a>

### 5.2.9. Siguiente lectura recomendada

Continúa con [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames).

<a id="5-3-notacion-de-transformaciones-entre-frames"></a>

## 5.3. Notación de transformaciones entre frames

La notación entre frames hace explícita la dirección de una transformación y permite comprobar composiciones mediante la cancelación algebraica de los nombres de los sistemas de referencia.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.3. Notación de transformaciones entre frames"]
    A --> N1["5.3.1. Significado de {}^{A}T_{B}"]
    A --> N2["5.3.2. Regla de cancelación de frames"]
    A --> N3["5.3.3. Notación de puntos"]
```


<a id="5-3-1-significado-de-a-t-b"></a>

### 5.3.1. Significado de ${}^{A}T_{B}$

Adoptaremos:

```math
{}^{A}T_{B}
```

como la transformación que describe la pose de `{B}` respecto a `{A}` y que permite convertir coordenadas desde `{B}` hacia `{A}`:

```math
{}^{A}p
=
{}^{A}T_{B}\;{}^{B}p.
```

El superíndice indica **el frame de destino de las coordenadas** y el subíndice indica **el frame de origen**.

<a id="5-3-2-regla-de-cancelacion"></a>

### 5.3.2. Regla de cancelación de frames

La notación permite leer composiciones casi como fracciones:

```math
{}^{A}T_{C}
=
{}^{A}T_{B}\;{}^{B}T_{C}.
```

El frame `{B}` aparece en el interior y “se cancela”. Esta regla no sustituye a la matemática, pero es una excelente comprobación de que el orden de multiplicación tiene sentido.

<a id="5-3-3-notacion-de-puntos"></a>

### 5.3.3. Notación de puntos

Es útil escribir explícitamente el frame de un punto:

```math
{}^{B}p
```

significa “coordenadas del punto $p$ expresadas en `{B}`”. Entonces:

```math
{}^{A}p
=
{}^{A}R_{B}\;{}^{B}p+{}^{A}t_{B}.
```

**Código del apartado:**

- [03_notacion_transformaciones_frames.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/03_notacion_transformaciones_frames.py) — El programa construye tres frames {A}, {B} y {C}. Primero sitúa {B} respecto a {A} mediante ${}^{A}T_{B}$ y después sitúa {C} respecto a {B} mediante ${}^{B}T_{C}$. A continuación compone ambas matrices para obtener ${}^{A}T_{C}={}^{A}T_{B}\,{}^{B}T_{C}$ y transforma el mismo punto desde {C} hasta {B} y después hasta {A}. Finalmente comprueba que ese resultado coincide con transformarlo directamente de {C} a {A}, haciendo visible la regla de cancelación de frames.

![Resultado del apartado 5.3: notación y composición entre frames](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/03_notacion_transformaciones_frames.png)

> La imagen final muestra los tres sistemas de referencia conectados y el punto expresado a lo largo de la cadena {C} → {B} → {A}. La disposición geométrica permite leer el orden de las matrices de la misma forma que la notación ${}^{A}T_{B}\,{}^{B}T_{C}$.

[03_notacion_transformaciones_frames.webm](https://github.com/user-attachments/assets/b1cf88df-dfcb-4820-a8a9-6d7dea38a42b)

> El vídeo introduce primero ${}^{A}T_{B}$, después añade ${}^{B}T_{C}$ y termina mostrando la transformación completa ${}^{A}T_{C}$. El mismo punto se convierte paso a paso de coordenadas de {C} a {B} y de {B} a {A}, comparándose al final con la transformación directa.

<a id="5-3-4-ideas-importantes"></a>

### 5.3.4. Ideas importantes

- La notación entre frames hace explícita la dirección de una transformación y permite comprobar composiciones mediante la cancelación algebraica de los nombres de los sistemas de referencia.
- Para dominar el subapartado conviene relacionar entre sí **Significado de ${}^{A}T_{B}$**, **Regla de cancelación de frames**, **Notación de puntos**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-3-5-errores-comunes"></a>

### 5.3.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="5-3-6-mini-resumen"></a>

### 5.3.6. Mini resumen

La notación entre frames hace explícita la dirección de una transformación y permite comprobar composiciones mediante la cancelación algebraica de los nombres de los sistemas de referencia.

<a id="5-3-7-conexiones-otros-apartados"></a>

### 5.3.7. Conexiones con otros apartados

- [5.2. Qué es un sistema de referencia o frame](#5-2-que-es-un-sistema-de-referencia-o-frame) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.4. Rotación activa frente a cambio pasivo de coordenadas](#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas) — continúa la progresión conceptual a partir de este resultado.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="5-3-8-relaciones-disciplinas"></a>

### 5.3.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-3-9-siguiente-lectura"></a>

### 5.3.9. Siguiente lectura recomendada

Continúa con [5.4. Rotación activa frente a cambio pasivo de coordenadas](#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas).

<a id="5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas"></a>

## 5.4. Rotación activa frente a cambio pasivo de coordenadas

Rotar activamente un vector y cambiar pasivamente sus coordenadas son preguntas geométricas distintas que pueden utilizar matrices estrechamente relacionadas; distinguir la interpretación evita errores de signo y de transposición.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.4. Rotación activa frente a cambio pasivo de coordenadas"]
    A --> N1["5.4.1. Rotación activa"]
    A --> N2["5.4.2. Cambio pasivo de coordenadas"]
    A --> N3["5.4.3. Cómo evitar confusiones"]
```


<a id="5-4-1-rotacion-activa"></a>

### 5.4.1. Rotación activa

En una transformación activa, el frame permanece fijo y el objeto geométrico rota. Si un vector $p$ está expresado en `{A}`:

```math
p' = Rp.
```

El resultado $p'$ es un vector físicamente rotado, todavía expresado en `{A}`.

<a id="5-4-2-cambio-pasivo"></a>

### 5.4.2. Cambio pasivo de coordenadas

En un cambio pasivo, el vector físico permanece fijo y cambiamos el frame desde el que lo describimos. Si ${}^{A}R_{B}$ expresa los ejes de B en A:

```math
{}^{A}p
=
{}^{A}R_{B}\;{}^{B}p.
```

Para volver:

```math
{}^{B}p
=
{}^{B}R_{A}\;{}^{A}p
=
({}^{A}R_{B})^T{}^{A}p.
```

Esto explica la aparente contradicción de signos que suele aparecer entre fórmulas de rotación 2D.

<a id="5-4-3-como-no-confundirse"></a>

### 5.4.3. Cómo evitar confusiones

Antes de multiplicar una matriz, responder siempre:

1. ¿Se está moviendo el vector o solo cambia el frame?
2. ¿En qué frame están expresadas las coordenadas de entrada?
3. ¿En qué frame quiero expresarlas al final?
4. ¿Qué representa exactamente la matriz?

Si se puede escribir la notación de frames en la ecuación, la mayoría de errores de transposición desaparecen.

**Código del apartado:**

- [04_rotacion_activa_pasiva.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/04_rotacion_activa_pasiva.py) — El programa coloca dos escenas equivalentes lado a lado. En la izquierda mantiene fijo el frame {A} y rota activamente el vector mediante $p'=Rp$. En la derecha mantiene fijo el vector físico y rota el frame {B} con la misma matriz $R$, por lo que sus nuevas coordenadas se calculan mediante ${}^{B}p=R^T{}^{A}p$. Así se muestra que $R$ y $R^T$ aparecen porque responden a preguntas geométricas distintas, no porque exista una contradicción entre convenciones.

![Resultado del apartado 5.4: rotación activa frente a cambio pasivo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/04_rotacion_activa_pasiva.png)

> La imagen final compara directamente ambos casos: a la izquierda el vector ha cambiado físicamente con los ejes fijos; a la derecha el vector permanece fijo y son los ejes del frame {B} los que han rotado. El panel muestra simultáneamente $Rp$ y $R^Tp$.

[04_rotacion_activa_pasiva.webm](https://github.com/user-attachments/assets/4d947c50-1b33-4ef3-85be-433cc073eece)

> El vídeo parte de dos configuraciones idénticas y aumenta progresivamente el mismo ángulo. En la escena activa se mueve el vector, mientras que en la pasiva se mueve el frame y cambian las coordenadas del vector fijo. Al final se comparan las expresiones $p'=Rp$ y ${}^{B}p=R^T{}^{A}p$.

<a id="5-4-4-ideas-importantes"></a>

### 5.4.4. Ideas importantes

- Rotar activamente un vector y cambiar pasivamente sus coordenadas son preguntas geométricas distintas que pueden utilizar matrices estrechamente relacionadas; distinguir la interpretación evita errores de signo y de transposición.
- Para dominar el subapartado conviene relacionar entre sí **Rotación activa**, **Cambio pasivo de coordenadas**, **Cómo evitar confusiones**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-4-5-errores-comunes"></a>

### 5.4.5. Errores comunes

- Mezclar una rotación activa del objeto con un cambio pasivo de coordenadas.
- Aplicar una transposición o una inversa sin justificar qué dirección de transformación se necesita.

<a id="5-4-6-mini-resumen"></a>

### 5.4.6. Mini resumen

Rotar activamente un vector y cambiar pasivamente sus coordenadas son preguntas geométricas distintas que pueden utilizar matrices estrechamente relacionadas; distinguir la interpretación evita errores de signo y de transposición.

<a id="5-4-7-conexiones-otros-apartados"></a>

### 5.4.7. Conexiones con otros apartados

- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.5. Pose: posición y orientación en una sola matriz](#5-5-pose-posicion-y-orientacion-en-una-sola-matriz) — continúa la progresión conceptual a partir de este resultado.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="5-4-8-relaciones-disciplinas"></a>

### 5.4.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-4-9-siguiente-lectura"></a>

### 5.4.9. Siguiente lectura recomendada

Continúa con [5.5. Pose: posición y orientación en una sola matriz](#5-5-pose-posicion-y-orientacion-en-una-sola-matriz).

<a id="5-5-pose-posicion-y-orientacion-en-una-sola-matriz"></a>

## 5.5. Pose: posición y orientación en una sola matriz

Una pose reúne posición y orientación y se expresa de forma compacta mediante una matriz homogénea que relaciona el frame de un cuerpo con otro frame de referencia.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.5. Pose: posición y orientación en una sola matriz"]
    A --> N1["5.5.1. Qué es una pose"]
    A --> N2["5.5.2. Pose de B respecto a A"]
    A --> N3["5.5.3. Ejemplo conceptual: cámara sobre el robot"]
```


<a id="5-5-1-definicion-pose"></a>

### 5.5.1. Qué es una pose

La **posición** responde dónde está un origen. La **orientación** responde cómo están girados sus ejes. La **pose** combina ambas.

En 3D una pose rígida tiene 6 grados de libertad: 3 de posición y 3 de orientación. La matriz homogénea usa 16 números, pero esos números están sujetos a restricciones; no son 16 grados de libertad independientes.

<a id="5-5-2-pose-de-b-respecto-a-a"></a>

### 5.5.2. Pose de B respecto a A

```math
{}^{A}T_{B}
=
\begin{bmatrix}
{}^{A}R_{B} & {}^{A}t_{B}\\
0 & 1
\end{bmatrix}.
```

- ${}^{A}R_{B}$: orientación de B respecto a A.
- ${}^{A}t_{B}$: posición del origen de B expresada en A.

La matriz no almacena “la posición de A y la de B por separado”; almacena una **relación relativa** entre frames.

<a id="5-5-3-ejemplo-camera-link"></a>

### 5.5.3. Ejemplo conceptual: cámara sobre el robot

Supongamos que `camera_link` está $0.30$ m delante y $0.20$ m por encima de `base_link`, y además tiene una orientación fija. Entonces ${}^{base}T_{camera}$ describe exactamente esa instalación física.

Si la cámara detecta un punto ${}^{camera}p$, podemos obtener sus coordenadas en el robot mediante:

```math
{}^{base}p
=
{}^{base}T_{camera}\;{}^{camera}p.
```

**Código del apartado:**

- [05_pose_posicion_orientacion.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/05_pose_posicion_orientacion.py) — El programa utiliza `base_link` y `camera_link` para construir una pose realista de cámara respecto al robot. La cámara adquiere progresivamente una posición $t=[0.30,0,0.20]^T$ y una orientación definida mediante roll, pitch y yaw, quedando ambas agrupadas en ${}^{base}T_{camera}$. Después transforma un punto detectado en coordenadas de `camera_link` hacia `base_link`, mostrando que una pose es precisamente la relación de posición y orientación entre dos frames.

![Resultado del apartado 5.5: pose de camera_link respecto a base_link](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/05_pose_posicion_orientacion.png)

> La imagen muestra el frame `camera_link` desplazado y orientado respecto a `base_link`, junto con el vector de traslación y un punto detectado por la cámara ya expresado en el frame del robot. Se visualizan simultáneamente las dos partes que forman una pose: posición y orientación.

[05_pose_posicion_orientacion.webm](https://github.com/user-attachments/assets/04a5df0b-232c-4072-a186-852b84212880)

> El vídeo comienza con `camera_link` coincidiendo con `base_link` y modifica progresivamente su posición y orientación hasta alcanzar la instalación final. En la última fase se utiliza ${}^{base}T_{camera}$ para convertir un punto medido por la cámara a coordenadas de `base_link`.

<a id="5-5-4-ideas-importantes"></a>

### 5.5.4. Ideas importantes

- Una pose reúne posición y orientación y se expresa de forma compacta mediante una matriz homogénea que relaciona el frame de un cuerpo con otro frame de referencia.
- Para dominar el subapartado conviene relacionar entre sí **Qué es una pose**, **Pose de B respecto a A**, **Ejemplo conceptual: cámara sobre el robot**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-5-5-errores-comunes"></a>

### 5.5.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="5-5-6-mini-resumen"></a>

### 5.5.6. Mini resumen

Una pose reúne posición y orientación y se expresa de forma compacta mediante una matriz homogénea que relaciona el frame de un cuerpo con otro frame de referencia.

<a id="5-5-7-conexiones-otros-apartados"></a>

### 5.5.7. Conexiones con otros apartados

- [5.4. Rotación activa frente a cambio pasivo de coordenadas](#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas) — aporta el contexto inmediatamente anterior para entender este concepto.
- [5.6. Cómo leer geométricamente una matriz homogénea](#5-6-como-leer-geometricamente-una-matriz-homogenea) — continúa la progresión conceptual a partir de este resultado.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="5-5-8-relaciones-disciplinas"></a>

### 5.5.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-5-9-siguiente-lectura"></a>

### 5.5.9. Siguiente lectura recomendada

Continúa con [5.6. Cómo leer geométricamente una matriz homogénea](#5-6-como-leer-geometricamente-una-matriz-homogenea).

<a id="5-6-como-leer-geometricamente-una-matriz-homogenea"></a>

## 5.6. Cómo leer geométricamente una matriz homogénea

Leer geométricamente una matriz homogénea significa interpretar las columnas de R como ejes del frame hijo y la traslación como la posición de su origen expresada en el frame padre.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["5.6. Cómo leer geométricamente una matriz homogénea"]
    A --> N1["5.6.1. Las columnas de R son los ejes del frame hijo"]
    A --> N2["5.6.2. La columna de traslación es el origen del frame hijo"]
    A --> N3["5.6.3. Comprobaciones de validez"]
```


<a id="5-6-1-columnas-de-r"></a>

### 5.6.1. Las columnas de R son los ejes del frame hijo

Si ${}^{A}R_{B}$ es una matriz de rotación, sus columnas son los ejes unitarios de `{B}` expresados en coordenadas de `{A}`:

```math
{}^{A}R_{B}
=
\begin{bmatrix}
| & | & |\\
{}^{A}\hat x_B & {}^{A}\hat y_B & {}^{A}\hat z_B\\
| & | & |
\end{bmatrix}.
```

Esta lectura permite inspeccionar una matriz y entender hacia dónde apunta cada eje del frame hijo.

<a id="5-6-2-columna-de-traslacion"></a>

### 5.6.2. La columna de traslación es el origen del frame hijo

El vector ${}^{A}t_{B}$ indica dónde está el origen de B medido con los ejes y unidades de A.

Por tanto, una matriz homogénea puede leerse como: **tres columnas de orientación + una columna de posición**.

<a id="5-6-3-comprobaciones-de-validez"></a>

### 5.6.3. Comprobaciones de validez

Para una pose rígida 3D válida:

- las tres columnas de $R$ deben ser unitarias;
- deben ser ortogonales;
- $\det(R)=1$;
- la última fila debe ser $[0,0,0,1]$.

**Código del apartado:**

- [06_leer_matriz_homogenea.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/05_frames_pose/06_leer_matriz_homogenea.py) — El programa parte de una matriz homogénea $4\times4$ concreta y la interpreta columna por columna. Primero identifica la cuarta columna como la posición del origen de {B} expresada en {A}; después dibuja sucesivamente la primera, segunda y tercera columna de $R$ como los ejes $x_B$, $y_B$ y $z_B$. Finalmente reconstruye el frame {B} completo y verifica que $R^TR=I$, que sus columnas tienen norma unitaria, que $\det(R)=1$ y que la última fila es $[0,0,0,1]$.

![Resultado del apartado 5.6: lectura geométrica de una matriz homogénea](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/05_frames_pose/06_leer_matriz_homogenea.png)

> La imagen final conecta directamente los números de una matriz con la geometría del frame que representa: las tres primeras columnas determinan las direcciones de sus ejes y la cuarta columna fija la posición de su origen.

[06_leer_matriz_homogenea.webm](https://github.com/user-attachments/assets/c40cf179-7874-4e67-b343-5dd985b7e339)

> El vídeo parte únicamente de la matriz numérica y va revelando su significado geométrico por etapas: primero la traslación, después los ejes $x_B$, $y_B$ y $z_B$, y finalmente el frame completo. La última fase muestra las comprobaciones que permiten confirmar que la matriz representa una pose rígida válida.

---

<a id="5-6-4-ideas-importantes"></a>

### 5.6.4. Ideas importantes

- Leer geométricamente una matriz homogénea significa interpretar las columnas de R como ejes del frame hijo y la traslación como la posición de su origen expresada en el frame padre.
- Para dominar el subapartado conviene relacionar entre sí **Las columnas de R son los ejes del frame hijo**, **La columna de traslación es el origen del frame hijo**, **Comprobaciones de validez**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="5-6-5-errores-comunes"></a>

### 5.6.5. Errores comunes

- Olvidar el papel de la coordenada w al distinguir puntos y direcciones.
- Normalizar automáticamente un vector homogéneo sin comprobar si w es cero o si se trata de una dirección.

<a id="5-6-6-mini-resumen"></a>

### 5.6.6. Mini resumen

Leer geométricamente una matriz homogénea significa interpretar las columnas de R como ejes del frame hijo y la traslación como la posición de su origen expresada en el frame padre.

<a id="5-6-7-conexiones-otros-apartados"></a>

### 5.6.7. Conexiones con otros apartados

- [5.5. Pose: posición y orientación en una sola matriz](#5-5-pose-posicion-y-orientacion-en-una-sola-matriz) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — continúa la progresión conceptual a partir de este resultado.

<a id="5-6-8-relaciones-disciplinas"></a>

### 5.6.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — TF2 materializa en software las relaciones entre sistemas de referencia.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — las extrínsecas de una cámara son relaciones de pose entre frames.

<a id="5-6-9-siguiente-lectura"></a>

### 5.6.9. Siguiente lectura recomendada

Continúa con [5.7. Mini resumen del apartado 5](#sec-5-mini-resumen).

<a id="sec-5-mini-resumen"></a>

## 5.7. Mini resumen del apartado 5

Las matrices homogéneas adquieren aquí su interpretación robótica: describen la pose de un frame respecto a otro. La notación de frames, la distinción activa/pasiva y la lectura geométrica de R y t son las herramientas básicas para no perder el significado físico de una matriz.

### 5.7.1. Ideas fundamentales

- [5.1. Estructura de una matriz homogénea 2D y 3D](#5-1-estructura-de-una-matriz-homogenea-2d-y-3d) — Una matriz homogénea rígida separa orientación y traslación en una estructura de bloques que permite transformar puntos y representar la pose relativa entre frames.
- [5.2. Qué es un sistema de referencia o frame](#5-2-que-es-un-sistema-de-referencia-o-frame) — Un frame combina un origen y una orientación; un mismo objeto físico puede tener coordenadas diferentes en frames distintos sin que el objeto haya cambiado.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — La notación entre frames hace explícita la dirección de una transformación y permite comprobar composiciones mediante la cancelación algebraica de los nombres de los sistemas de referencia.
- [5.4. Rotación activa frente a cambio pasivo de coordenadas](#5-4-rotacion-activa-frente-a-cambio-pasivo-de-coordenadas) — Rotar activamente un vector y cambiar pasivamente sus coordenadas son preguntas geométricas distintas que pueden utilizar matrices estrechamente relacionadas; distinguir la interpretación evita errores de signo y de transposición.
- [5.5. Pose: posición y orientación en una sola matriz](#5-5-pose-posicion-y-orientacion-en-una-sola-matriz) — Una pose reúne posición y orientación y se expresa de forma compacta mediante una matriz homogénea que relaciona el frame de un cuerpo con otro frame de referencia.
- [5.6. Cómo leer geométricamente una matriz homogénea](#5-6-como-leer-geometricamente-una-matriz-homogenea) — Leer geométricamente una matriz homogénea significa interpretar las columnas de R como ejes del frame hijo y la traslación como la posición de su origen expresada en el frame padre.

### 5.7.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="6-composicion-inversion-y-cadenas-de-transformaciones"></a>

# 6. Composición, inversión y cadenas de transformaciones

Una de las principales razones para utilizar matrices homogéneas es que permiten encadenar muchas relaciones entre frames mediante productos matriciales. En robótica esta operación aparece continuamente: para convertir un punto detectado por una cámara al frame del robot, del robot al mundo, o para obtener la pose relativa entre dos sensores.

## Bibliografía y enlaces de interés

- [Modern Robotics — Homogeneous Transformation Matrices](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/) — composición, inversa y usos de matrices homogéneas.
- [Modern Robotics — Exponential Coordinates of Rigid-Body Motion](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/) — relación entre transformaciones rígidas y movimientos en $SE(3)$.
- [Joan Solà et al. — A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) — operaciones, composición y perturbaciones sobre grupos de Lie.

## 🧠 Mapa del apartado 6

```mermaid
flowchart LR
    A["6. Composición e inversión"] --> B["6.1. Composición"]
    A --> C["6.2. Orden"]
    A --> D["6.3. Inversa"]
    A --> E["6.4. Transformación relativa"]
    A --> F["6.5. Cadenas de frames"]
    A --> G["6.6. Ejemplo numérico"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-1-composicion-de-transformaciones-homogeneas" "Ir a 6.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-2-el-orden-de-multiplicacion-importa" "Ir a 6.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-3-inversa-de-una-transformacion-rigida" "Ir a 6.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-4-transformacion-relativa-entre-dos-frames" "Ir a 6.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-5-cadenas-world-robot-sensor-objeto" "Ir a 6.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#6-6-ejemplo-numerico-completo-con-varios-frames" "Ir a 6.6"
```

<a id="6-1-composicion-de-transformaciones-homogeneas"></a>

## 6.1. Composición de transformaciones homogéneas

Componer transformaciones homogéneas permite sustituir una cadena de cambios de frame por una única transformación equivalente, manteniendo la coherencia de las orientaciones y traslaciones.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.1. Composición de transformaciones homogéneas"]
    A --> N1["6.1.1. Regla básica"]
    A --> N2["6.1.2. Desarrollo por bloques"]
    A --> N3["6.1.3. Ventaja práctica"]
```


<a id="6-1-1-regla-basica"></a>

### 6.1.1. Regla básica

Si conocemos ${}^{A}T_{B}$ y ${}^{B}T_{C}$, la pose de C respecto a A es:

```math
{}^{A}T_{C}
=
{}^{A}T_{B}\;{}^{B}T_{C}.
```

Esta operación compone simultáneamente orientación y traslación.

<a id="6-1-2-desarrollo-por-bloques"></a>

### 6.1.2. Desarrollo por bloques

Sean:

```math
T_1=
\begin{bmatrix}R_1&t_1\\0&1\end{bmatrix},
\qquad
T_2=
\begin{bmatrix}R_2&t_2\\0&1\end{bmatrix}.
```

Entonces:

```math
T_2T_1
=
\begin{bmatrix}
R_2R_1 & R_2t_1+t_2\\
0 & 1
\end{bmatrix}.
```

Aparece exactamente la fórmula que antes obteníamos al componer transformaciones afines por separado.

<a id="6-1-3-ventaja"></a>

### 6.1.3. Ventaja práctica

Ya no necesitamos transportar una matriz y un vector como objetos separados. Una única matriz contiene toda la transformación y puede almacenarse, invertirse y concatenarse de forma uniforme.

**Código del apartado:**

- [01_composicion_homogeneas.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/01_composicion_homogeneas.py) — El programa construye los frames {A}, {B} y {C} mediante las transformaciones ${}^{A}T_{B}$ y ${}^{B}T_{C}$, y calcula directamente ${}^{A}T_{C}={}^{A}T_{B}\,{}^{B}T_{C}$. Además descompone el resultado para comprobar numéricamente que el bloque de rotación cumple $R_2R_1$ y que la traslación compuesta cumple $R_2t_1+t_2$. Finalmente transforma un punto definido en {C} hasta {A} usando la matriz homogénea compuesta.

![Resultado del apartado 6.1: composición de transformaciones homogéneas](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/01_composicion_homogeneas.png)

> La imagen final muestra los tres frames de la cadena y las dos relaciones locales que, al componerse, determinan directamente la pose de {C} respecto a {A}. El panel numérico confirma que la multiplicación de matrices reproduce exactamente la composición por bloques.

[01_composicion_homogeneas.webm](https://github.com/user-attachments/assets/56141784-2b02-4792-ae6d-dd1cae467af6)

> El vídeo parte únicamente del frame {A}, construye progresivamente ${}^{A}T_{B}$ y después añade ${}^{B}T_{C}$. La última fase muestra la transformación compuesta ${}^{A}T_{C}$ y compara sus bloques de rotación y traslación con las fórmulas $R_2R_1$ y $R_2t_1+t_2$.

<a id="6-1-4-ideas-importantes"></a>

### 6.1.4. Ideas importantes

- Componer transformaciones homogéneas permite sustituir una cadena de cambios de frame por una única transformación equivalente, manteniendo la coherencia de las orientaciones y traslaciones.
- Para dominar el subapartado conviene relacionar entre sí **Regla básica**, **Desarrollo por bloques**, **Ventaja práctica**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-1-5-errores-comunes"></a>

### 6.1.5. Errores comunes

- Multiplicar en el orden intuitivo de lectura sin respetar que, con vectores columna, la derecha actúa primero.
- Suponer conmutatividad y cambiar el orden de dos transformaciones sin comprobar el significado geométrico.

<a id="6-1-6-mini-resumen"></a>

### 6.1.6. Mini resumen

Componer transformaciones homogéneas permite sustituir una cadena de cambios de frame por una única transformación equivalente, manteniendo la coherencia de las orientaciones y traslaciones.

<a id="6-1-7-conexiones-otros-apartados"></a>

### 6.1.7. Conexiones con otros apartados

- [5.6. Cómo leer geométricamente una matriz homogénea](#5-6-como-leer-geometricamente-una-matriz-homogenea) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.2. El orden de multiplicación importa](#6-2-el-orden-de-multiplicacion-importa) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-1-8-relaciones-disciplinas"></a>

### 6.1.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-1-9-siguiente-lectura"></a>

### 6.1.9. Siguiente lectura recomendada

Continúa con [6.2. El orden de multiplicación importa](#6-2-el-orden-de-multiplicacion-importa).

<a id="6-2-el-orden-de-multiplicacion-importa"></a>

## 6.2. El orden de multiplicación importa

El orden de multiplicación forma parte del significado geométrico: con vectores columna, invertir dos matrices suele describir una operación física diferente.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.2. El orden de multiplicación importa"]
    A --> N1["6.2.1. No conmutatividad"]
    A --> N2["6.2.2. Con vectores columna, la derecha actúa primero"]
    A --> N3["6.2.3. Ejemplo conceptual"]
```


<a id="6-2-1-no-conmutatividad"></a>

### 6.2.1. No conmutatividad

En general:

```math
T_2T_1\neq T_1T_2.
```

Rotar un objeto alrededor del origen y después trasladarlo no es lo mismo que trasladarlo primero y rotarlo después: en el segundo caso la traslación también cambia de dirección respecto al frame global.

<a id="6-2-2-derecha-primero"></a>

### 6.2.2. Con vectores columna, la derecha actúa primero

```math
p'=T_2T_1p
```

significa:

1. aplicar $T_1$ a $p$;
2. aplicar $T_2$ al resultado.

Este detalle debe leerse siempre junto a la notación de frames, ya que una cadena válida también debe respetar la cancelación de índices.

<a id="6-2-3-ejemplo-rotar-trasladar"></a>

### 6.2.3. Ejemplo conceptual

Si un punto se encuentra a un metro del origen en $x$, una rotación de $90^\circ$ alrededor del origen lo mueve al eje $y$. Si primero trasladamos el punto lejos del origen y luego rotamos todo alrededor del origen, su trayectoria es un arco mucho mayor. El orden cambia el centro efectivo alrededor del que se observa la operación.

**Código del apartado:**

- [02_orden_multiplicacion.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/02_orden_multiplicacion.py) — El programa utiliza el mismo punto, una rotación de $90^\circ$ y una misma traslación para comparar los productos $T\cdot R$ y $R\cdot T$. En $T\cdot R$ la rotación actúa primero y después se traslada el resultado; en $R\cdot T$ la traslación actúa primero y después todo gira alrededor del origen. El código registra ambas trayectorias y calcula la diferencia entre las posiciones finales, haciendo visible la no conmutatividad y la regla de que, con vectores columna, la matriz situada a la derecha actúa primero.

![Resultado del apartado 6.2: el orden de multiplicación importa](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/02_orden_multiplicacion.png)

> La imagen final superpone las dos trayectorias y los dos resultados finales. Aunque las transformaciones utilizadas son exactamente las mismas, cambiar su orden produce posiciones distintas porque también cambia el camino geométrico seguido por el punto.

[02_orden_multiplicacion.webm](https://github.com/user-attachments/assets/58f1d37f-075f-4386-b119-5d472da336a7)

> El vídeo ejecuta primero $T\cdot R$: rota el punto alrededor del origen y luego lo traslada. Después ejecuta $R\cdot T$: primero lo desplaza y después rota el punto ya trasladado alrededor del origen. Al final se muestran simultáneamente las dos trayectorias y sus posiciones finales.

<a id="6-2-4-ideas-importantes"></a>

### 6.2.4. Ideas importantes

- El orden de multiplicación forma parte del significado geométrico: con vectores columna, invertir dos matrices suele describir una operación física diferente.
- Para dominar el subapartado conviene relacionar entre sí **No conmutatividad**, **Con vectores columna, la derecha actúa primero**, **Ejemplo conceptual**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-2-5-errores-comunes"></a>

### 6.2.5. Errores comunes

- Multiplicar en el orden intuitivo de lectura sin respetar que, con vectores columna, la derecha actúa primero.
- Suponer conmutatividad y cambiar el orden de dos transformaciones sin comprobar el significado geométrico.

<a id="6-2-6-mini-resumen"></a>

### 6.2.6. Mini resumen

El orden de multiplicación forma parte del significado geométrico: con vectores columna, invertir dos matrices suele describir una operación física diferente.

<a id="6-2-7-conexiones-otros-apartados"></a>

### 6.2.7. Conexiones con otros apartados

- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.3. Inversa de una transformación rígida](#6-3-inversa-de-una-transformacion-rigida) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-2-8-relaciones-disciplinas"></a>

### 6.2.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-2-9-siguiente-lectura"></a>

### 6.2.9. Siguiente lectura recomendada

Continúa con [6.3. Inversa de una transformación rígida](#6-3-inversa-de-una-transformacion-rigida).

<a id="6-3-inversa-de-una-transformacion-rigida"></a>

## 6.3. Inversa de una transformación rígida

La inversa de una transformación rígida invierte la dirección entre frames y puede calcularse eficientemente usando R^T y -R^T t, sin recurrir a una inversión matricial genérica.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.3. Inversa de una transformación rígida"]
    A --> N1["6.3.1. Significado geométrico"]
    A --> N2["6.3.2. Fórmula cerrada"]
    A --> N3["6.3.3. Derivación breve"]
    A --> N4["6.3.4. Comprobación"]
```


<a id="6-3-1-significado-geometrico"></a>

### 6.3.1. Significado geométrico

Si ${}^{A}T_{B}$ transforma coordenadas de B a A, su inversa transforma de A a B:

```math
{}^{B}T_{A}
=
({}^{A}T_{B})^{-1}.
```

Invertir una transformación equivale a recorrer la relación entre frames en sentido contrario.

<a id="6-3-2-formula-cerrada"></a>

### 6.3.2. Fórmula cerrada

Para:

```math
T=
\begin{bmatrix}
R&t\\0&1
\end{bmatrix},
```

la inversa es:

```math
T^{-1}
=
\begin{bmatrix}
R^T & -R^Tt\\
0 & 1
\end{bmatrix}.
```

No basta con usar $-t$. La traslación inversa debe expresarse en el frame invertido, por eso aparece $-R^Tt$.

<a id="6-3-3-derivacion"></a>

### 6.3.3. Derivación breve

Buscamos:

```math
\begin{bmatrix}R&t\\0&1\end{bmatrix}
\begin{bmatrix}R^T&u\\0&1\end{bmatrix}
=
I.
```

El bloque de rotación da $RR^T=I$. El bloque de traslación exige:

```math
Ru+t=0,
```

por lo que:

```math
u=-R^Tt.
```

<a id="6-3-4-comprobacion"></a>

### 6.3.4. Comprobación

Una implementación debería verificar:

```math
TT^{-1}\approx I,
\qquad
T^{-1}T\approx I.
```

La aproximación aparece por errores de punto flotante.

**Código del apartado:**

- [03_inversa_transformacion_rigida.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/03_inversa_transformacion_rigida.py) — El programa genera de forma reproducible una transformación rígida válida entre los frames {A} y {B}. Calcula su inversa mediante la fórmula por bloques $R^T$ y $-R^Tt$, la compara con `numpy.linalg.inv` y verifica numéricamente tanto $TT^{-1}\approx I$ como $T^{-1}T\approx I$. La visualización utiliza la misma relación geométrica en los dos sentidos para reforzar que invertir una transformación equivale a recorrer la conexión entre frames al revés.

![Resultado del apartado 6.3: inversa de una transformación rígida](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/03_inversa_transformacion_rigida.png)

> La imagen final muestra los frames {A} y {B} y el recorrido inverso desde {B} hacia {A}. En el panel se observa que la traslación inversa no es simplemente $-t$, sino $-R^Tt$, y que la fórmula cerrada coincide con la inversión numérica general.

[03_inversa_transformacion_rigida.webm](https://github.com/user-attachments/assets/787a696f-b2f1-4800-a848-044442858584)

> El vídeo recorre primero la relación asociada a ${}^{A}T_{B}$ desde {A} hacia {B}. Después construye $T^{-1}$ mediante $R^T$ y $-R^Tt$ y recorre la misma relación en sentido contrario. La fase final muestra los errores numéricos de las comprobaciones con la identidad.

<a id="6-3-5-ideas-importantes"></a>

### 6.3.5. Ideas importantes

- La inversa de una transformación rígida invierte la dirección entre frames y puede calcularse eficientemente usando R^T y -R^T t, sin recurrir a una inversión matricial genérica.
- Para dominar el subapartado conviene relacionar entre sí **Significado geométrico**, **Fórmula cerrada**, **Derivación breve**, **Comprobación**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-3-6-errores-comunes"></a>

### 6.3.6. Errores comunes

- Invertir la transformación equivocada y obtener la relación en la dirección contraria.
- Usar una inversión matricial genérica sin aprovechar la estructura rígida de R y t.

<a id="6-3-7-mini-resumen"></a>

### 6.3.7. Mini resumen

La inversa de una transformación rígida invierte la dirección entre frames y puede calcularse eficientemente usando R^T y -R^T t, sin recurrir a una inversión matricial genérica.

<a id="6-3-8-conexiones-otros-apartados"></a>

### 6.3.8. Conexiones con otros apartados

- [6.2. El orden de multiplicación importa](#6-2-el-orden-de-multiplicacion-importa) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.4. Transformación relativa entre dos frames](#6-4-transformacion-relativa-entre-dos-frames) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-3-9-relaciones-disciplinas"></a>

### 6.3.9. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-3-10-siguiente-lectura"></a>

### 6.3.10. Siguiente lectura recomendada

Continúa con [6.4. Transformación relativa entre dos frames](#6-4-transformacion-relativa-entre-dos-frames).

<a id="6-4-transformacion-relativa-entre-dos-frames"></a>

## 6.4. Transformación relativa entre dos frames

Una transformación relativa entre dos frames se obtiene combinando una transformación conocida con la inversa adecuada, y es una de las operaciones más frecuentes en sistemas multisensor.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.4. Transformación relativa entre dos frames"]
    A --> N1["6.4.1. Problema típico"]
    A --> N2["6.4.2. Solución mediante inversión y composición"]
    A --> N3["6.4.3. Aplicación entre sensores"]
```


<a id="6-4-1-problema"></a>

### 6.4.1. Problema típico

Supongamos que conocemos las poses de dos sensores B y C respecto a un frame común A:

```math
{}^{A}T_{B},
\qquad
{}^{A}T_{C}.
```

Queremos conocer la pose de C vista desde B.

<a id="6-4-2-solucion"></a>

### 6.4.2. Solución mediante inversión y composición

```math
{}^{B}T_{C}
=
{}^{B}T_{A}\;{}^{A}T_{C}
=
({}^{A}T_{B})^{-1}\;{}^{A}T_{C}.
```

Los índices muestran claramente el razonamiento.

<a id="6-4-3-aplicacion-sensores"></a>

### 6.4.3. Aplicación entre sensores

Esta operación aparece al convertir una detección de una cámara al frame de un LiDAR, o al comparar las poses de dos cámaras calibradas respecto al mismo robot.

**Código del apartado:**

- [04_transformacion_relativa.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/04_transformacion_relativa.py) — El programa define las poses de {B} y {C} respecto a un frame común {A} y calcula la relación directa ${}^{B}T_{C}=({}^{A}T_{B})^{-1}{}^{A}T_{C}$. La animación hace visible el razonamiento {B} → {A} → {C} y dibuja progresivamente la relación relativa entre {B} y {C}. Además transforma un punto definido en {C} hacia {B} y comprueba que, al llevarlo después a {A}, coincide con la transformación directa {C} → {A}.

![Resultado del apartado 6.4: transformación relativa entre dos frames](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/04_transformacion_relativa.png)

> La imagen final muestra los frames {B} y {C} conocidos respecto a {A} y la nueva relación directa entre ellos. El frame común {A} sirve para calcular la transformación relativa, pero desaparece de la expresión final al componerse los índices.

[04_transformacion_relativa.webm](https://github.com/user-attachments/assets/f5908ff4-37d9-4a67-81a4-cc037d911a56)

> El vídeo comienza mostrando por separado ${}^{A}T_{B}$ y ${}^{A}T_{C}$. Después se invierte la primera relación para recorrer {B} → {A} y se compone con {A} → {C}. La línea directa entre {B} y {C} aparece progresivamente hasta representar ${}^{B}T_{C}$.

<a id="6-4-4-ideas-importantes"></a>

### 6.4.4. Ideas importantes

- Una transformación relativa entre dos frames se obtiene combinando una transformación conocida con la inversa adecuada, y es una de las operaciones más frecuentes en sistemas multisensor.
- Para dominar el subapartado conviene relacionar entre sí **Problema típico**, **Solución mediante inversión y composición**, **Aplicación entre sensores**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-4-5-errores-comunes"></a>

### 6.4.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="6-4-6-mini-resumen"></a>

### 6.4.6. Mini resumen

Una transformación relativa entre dos frames se obtiene combinando una transformación conocida con la inversa adecuada, y es una de las operaciones más frecuentes en sistemas multisensor.

<a id="6-4-7-conexiones-otros-apartados"></a>

### 6.4.7. Conexiones con otros apartados

- [6.3. Inversa de una transformación rígida](#6-3-inversa-de-una-transformacion-rigida) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-4-8-relaciones-disciplinas"></a>

### 6.4.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-4-9-siguiente-lectura"></a>

### 6.4.9. Siguiente lectura recomendada

Continúa con [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto).

<a id="6-5-cadenas-world-robot-sensor-objeto"></a>

## 6.5. Cadenas world → robot → sensor → objeto

Las cadenas world → robot → sensor → objeto permiten razonar localmente y componer relaciones hasta expresar cualquier dato en el frame que necesita el algoritmo consumidor.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.5. Cadenas world → robot → sensor → objeto"]
    A --> N1["6.5.1. Construcción de una cadena"]
    A --> N2["6.5.2. Transformar un punto detectado"]
    A --> N3["6.5.3. Por qué esta estructura escala bien"]
```


<a id="6-5-1-cadena-de-frames"></a>

### 6.5.1. Construcción de una cadena

Supongamos:

```text
world → base_link → camera_link → objeto
```

Si conocemos:

```math
{}^{world}T_{base},
\quad
{}^{base}T_{camera},
\quad
{}^{camera}T_{obj},
```

entonces:

```math
{}^{world}T_{obj}
=
{}^{world}T_{base}
{}^{base}T_{camera}
{}^{camera}T_{obj}.
```

<a id="6-5-2-transformar-un-punto-detectado"></a>

### 6.5.2. Transformar un punto detectado

Si la cámara mide un punto ${}^{camera}p$, no necesitamos necesariamente una pose completa del objeto. Para expresarlo en world:

```math
{}^{world}p
=
{}^{world}T_{base}
{}^{base}T_{camera}
{}^{camera}p.
```

<a id="6-5-3-por-que-la-cadena-es-util"></a>

### 6.5.3. Por qué esta estructura escala bien

Cada dispositivo o parte del robot solo necesita publicar su relación local con otro frame. El sistema puede componer automáticamente relaciones largas sin que cada nodo conozca toda la geometría del robot. Esta idea es exactamente la que aprovecha TF2.

**Código del apartado:**

- [05_cadena_frames.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/05_cadena_frames.py) — El programa representa la cadena `world → base_link → camera_link → objeto`. Construye ${}^{world}T_{base}$, ${}^{base}T_{camera}$ y ${}^{camera}T_{obj}$, y las compone para obtener continuamente ${}^{world}T_{obj}$. Durante la animación el robot se desplaza y gira y la cámara modifica su orientación relativa, por lo que la pose global del objeto se actualiza automáticamente. También transforma un punto medido en `camera_link` hasta `world` utilizando únicamente la cadena necesaria para ese punto.

![Resultado del apartado 6.5: cadena world, robot, sensor y objeto](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/05_cadena_frames.png)

> La imagen final muestra la jerarquía completa de frames y las relaciones locales entre elementos consecutivos. La pose del objeto en `world` no se define de forma independiente: aparece como resultado de multiplicar todas las transformaciones de la cadena.

[05_cadena_frames.webm](https://github.com/user-attachments/assets/ad579e48-e191-4328-9852-337d12a85ea1)

> El vídeo parte de la cadena inicial y mueve progresivamente `base_link` mientras también cambia la orientación de `camera_link`. Cada cambio local modifica automáticamente la posición y orientación globales del objeto. El panel muestra simultáneamente la composición de la pose del objeto y la transformación de un punto detectado por la cámara hasta `world`.

<a id="6-5-4-ideas-importantes"></a>

### 6.5.4. Ideas importantes

- Las cadenas world → robot → sensor → objeto permiten razonar localmente y componer relaciones hasta expresar cualquier dato en el frame que necesita el algoritmo consumidor.
- Para dominar el subapartado conviene relacionar entre sí **Construcción de una cadena**, **Transformar un punto detectado**, **Por qué esta estructura escala bien**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-5-5-errores-comunes"></a>

### 6.5.5. Errores comunes

- Componer matrices cuyos frames intermedios no son compatibles.
- Perder la trazabilidad del frame en el que está expresado el punto después de cada operación.

<a id="6-5-6-mini-resumen"></a>

### 6.5.6. Mini resumen

Las cadenas world → robot → sensor → objeto permiten razonar localmente y componer relaciones hasta expresar cualquier dato en el frame que necesita el algoritmo consumidor.

<a id="6-5-7-conexiones-otros-apartados"></a>

### 6.5.7. Conexiones con otros apartados

- [6.4. Transformación relativa entre dos frames](#6-4-transformacion-relativa-entre-dos-frames) — aporta el contexto inmediatamente anterior para entender este concepto.
- [6.6. Ejemplo numérico completo con varios frames](#6-6-ejemplo-numerico-completo-con-varios-frames) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-5-8-relaciones-disciplinas"></a>

### 6.5.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-5-9-siguiente-lectura"></a>

### 6.5.9. Siguiente lectura recomendada

Continúa con [6.6. Ejemplo numérico completo con varios frames](#6-6-ejemplo-numerico-completo-con-varios-frames).

<a id="6-6-ejemplo-numerico-completo-con-varios-frames"></a>

## 6.6. Ejemplo numérico completo con varios frames

Un ejemplo numérico completo permite verificar que composición e inversión son operaciones mutuamente coherentes y que la notación de frames determina el orden correcto.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["6.6. Ejemplo numérico completo con varios frames"]
    A --> N1["6.6.1. Definir las transformaciones"]
    A --> N2["6.6.2. Transformar el punto a A"]
    A --> N3["6.6.3. Volver a B con la inversa"]
```


<a id="6-6-1-definir-transformaciones"></a>

### 6.6.1. Definir las transformaciones

Consideremos un ejemplo 2D homogéneo para poder calcularlo a mano. El frame B está rotado $90^\circ$ respecto a A y su origen se encuentra en $(2,1)$ de A:

```math
{}^{A}T_{B}
=
\begin{bmatrix}
0 & -1 & 2\\
1 & 0 & 1\\
0 & 0 & 1
\end{bmatrix}.
```

Un punto tiene coordenadas en B:

```math
{}^{B}\tilde p
=
\begin{bmatrix}1\\2\\1\end{bmatrix}.
```

<a id="6-6-2-transformar-punto"></a>

### 6.6.2. Transformar el punto a A

```math
{}^{A}\tilde p
=
{}^{A}T_{B}\;{}^{B}\tilde p
=
\begin{bmatrix}
0 & -1 & 2\\
1 & 0 & 1\\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}1\\2\\1\end{bmatrix}
=
\begin{bmatrix}0\\2\\1\end{bmatrix}.
```

La operación puede interpretarse como rotar el vector local `[1,2]` y después sumar la posición del origen de B.

<a id="6-6-3-volver-con-la-inversa"></a>

### 6.6.3. Volver a B con la inversa

La inversa es:

```math
{}^{B}T_{A}
=
\begin{bmatrix}
0 & 1 & -1\\
-1 & 0 & 2\\
0 & 0 & 1
\end{bmatrix}.
```

Aplicando ${}^{B}T_{A}$ a `[0,2,1]^T` recuperamos `[1,2,1]^T`.

**Código del apartado:**

- [06_ejemplo_numerico_frames.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/06_composicion_inversion/06_ejemplo_numerico_frames.py) — El programa reproduce exactamente el ejemplo 2D de este subapartado con ${}^{A}T_{B}$, ${}^{B}\tilde p=[1,2,1]^T$ y el resultado ${}^{A}\tilde p=[0,2,1]^T$. Después calcula ${}^{B}T_{A}$ y comprueba que la transformación inversa recupera el punto original. En una segunda parte extiende el mismo procedimiento a 3D mediante tres frames {A}, {B} y {C}, compone dos matrices $4\times4$, transforma un punto de {C} hasta {A} y verifica la ida y vuelta con la inversa de la transformación compuesta.

![Resultado del apartado 6.6: ejemplo numérico completo con varios frames](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/06_composicion_inversion/06_ejemplo_numerico_frames.png)

> La imagen final corresponde a la extensión 3D y muestra la cadena {A} → {B} → {C} junto con el punto transformado. El panel confirma que el punto puede llevarse desde {C} hasta {A} mediante la composición y recuperarse después con la inversa, reproduciendo en 3D la misma lógica demostrada previamente a mano en 2D.

[06_ejemplo_numerico_frames.webm](https://github.com/user-attachments/assets/99a6772e-cb07-48ad-9b39-1d6a8f3970a7)

> El vídeo comienza reproduciendo el ejemplo 2D de la Wiki: sitúa el frame {B} con una rotación de $90^\circ$ y origen $(2,1)$, transforma $[1,2,1]^T$ hasta $[0,2,1]^T$ y verifica la vuelta con la inversa. Después la escena pasa a 3D, añade un tercer frame {C} y repite la composición, transformación e inversión sobre una cadena de matrices $4\times4$.

---

<a id="6-6-4-ideas-importantes"></a>

### 6.6.4. Ideas importantes

- Un ejemplo numérico completo permite verificar que composición e inversión son operaciones mutuamente coherentes y que la notación de frames determina el orden correcto.
- Para dominar el subapartado conviene relacionar entre sí **Definir las transformaciones**, **Transformar el punto a A**, **Volver a B con la inversa**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="6-6-5-errores-comunes"></a>

### 6.6.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="6-6-6-mini-resumen"></a>

### 6.6.6. Mini resumen

Un ejemplo numérico completo permite verificar que composición e inversión son operaciones mutuamente coherentes y que la notación de frames determina el orden correcto.

<a id="6-6-7-conexiones-otros-apartados"></a>

### 6.6.7. Conexiones con otros apartados

- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.1. Ángulos de Euler y roll-pitch-yaw](#7-1-angulos-de-euler-y-roll-pitch-yaw) — continúa la progresión conceptual a partir de este resultado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="6-6-8-relaciones-disciplinas"></a>

### 6.6.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — las consultas TF2 realizan composición e inversión de relaciones entre frames.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — pose graphs y Graph SLAM almacenan transformaciones relativas como restricciones entre nodos.

<a id="6-6-9-siguiente-lectura"></a>

### 6.6.9. Siguiente lectura recomendada

Continúa con [6.7. Mini resumen del apartado 6](#sec-6-mini-resumen).

<a id="sec-6-mini-resumen"></a>

## 6.7. Mini resumen del apartado 6

Composición, inversión y transformaciones relativas convierten relaciones locales entre frames en cadenas globales coherentes. El orden de multiplicación no es un detalle algebraico: codifica qué sistema de referencia se utiliza en cada paso.

### 6.7.1. Ideas fundamentales

- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — Componer transformaciones homogéneas permite sustituir una cadena de cambios de frame por una única transformación equivalente, manteniendo la coherencia de las orientaciones y traslaciones.
- [6.2. El orden de multiplicación importa](#6-2-el-orden-de-multiplicacion-importa) — El orden de multiplicación forma parte del significado geométrico: con vectores columna, invertir dos matrices suele describir una operación física diferente.
- [6.3. Inversa de una transformación rígida](#6-3-inversa-de-una-transformacion-rigida) — La inversa de una transformación rígida invierte la dirección entre frames y puede calcularse eficientemente usando R^T y -R^T t, sin recurrir a una inversión matricial genérica.
- [6.4. Transformación relativa entre dos frames](#6-4-transformacion-relativa-entre-dos-frames) — Una transformación relativa entre dos frames se obtiene combinando una transformación conocida con la inversa adecuada, y es una de las operaciones más frecuentes en sistemas multisensor.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — Las cadenas world → robot → sensor → objeto permiten razonar localmente y componer relaciones hasta expresar cualquier dato en el frame que necesita el algoritmo consumidor.
- [6.6. Ejemplo numérico completo con varios frames](#6-6-ejemplo-numerico-completo-con-varios-frames) — Un ejemplo numérico completo permite verificar que composición e inversión son operaciones mutuamente coherentes y que la notación de frames determina el orden correcto.

### 6.7.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [7.1. Ángulos de Euler y roll-pitch-yaw](#7-1-angulos-de-euler-y-roll-pitch-yaw). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="7-formas-de-representacion-de-la-orientacion-y-la-pose"></a>

# 7. Formas de representación de la orientación y la pose

Una matriz de rotación es robusta y geométricamente clara, pero utiliza nueve números para representar solo tres grados de libertad. En robótica se utilizan otras parametrizaciones según la tarea: ángulos de Euler, eje-ángulo, vector de Rodrigues, cuaterniones y coordenadas exponenciales. $SO(3)$ y $SE(3)$ proporcionan el marco matemático común que explica por qué estas representaciones están relacionadas.

> **Alcance:** este apartado desarrolla lo necesario para comprender y convertir representaciones de orientación y pose. Denavit–Hartenberg, Jacobianos y cinemática de manipuladores se dejan expresamente para una futura hoja dedicada a robótica de manipuladores.

## Bibliografía y enlaces de interés

- [Modern Robotics — Exponential Coordinates of Rotation, Part 1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-3-exponential-coordinates-of-rotation-part-1-of-2/) — eje-ángulo, coordenadas exponenciales y $so(3)$.
- [Modern Robotics — Exponential Coordinates of Rotation, Part 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-3-exponential-coordinates-of-rotation-part-2-of-2/) — exponencial/logaritmo y relación con $SO(3)$.
- [Modern Robotics — Exponential Coordinates of Rigid-Body Motion](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/) — extensión a $SE(3)$ y $se(3)$.
- [Joan Solà — Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508) — tratamiento detallado de cuaterniones y rotaciones.
- [Joan Solà et al. — A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) — introducción práctica a grupos y álgebras de Lie en robótica.
- [OpenCV calib3d — Rodrigues](https://docs.opencv.org/4.11.0/d9/d0c/group__calib3d.html) — conversión implementada entre vector de rotación y matriz.

## 🧠 Mapa del apartado 7

```mermaid
flowchart LR
    A["7. Representaciones"] --> B["7.1. Euler / RPY"]
    A --> C["7.2. Eje-ángulo / Rodrigues"]
    A --> D["7.3. Cuaterniones"]
    A --> E["7.4. SO(3)"]
    A --> F["7.5. SE(3)"]
    A --> G["7.6. so(3) y se(3)"]
    A --> H["7.7. Exp y Log"]
    A --> I["7.8. Comparación"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-1-angulos-de-euler-y-roll-pitch-yaw" "Ir a 7.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-2-eje-angulo-y-formula-de-rodrigues" "Ir a 7.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-3-cuaterniones" "Ir a 7.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-4-el-grupo-so3" "Ir a 7.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-5-el-grupo-se3" "Ir a 7.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-6-algebras-de-lie-so3-y-se3" "Ir a 7.6"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-7-mapas-exponencial-y-logaritmico" "Ir a 7.7"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#7-8-comparacion-y-conversiones-entre-representaciones" "Ir a 7.8"
```

<a id="7-1-angulos-de-euler-y-roll-pitch-yaw"></a>

## 7.1. Ángulos de Euler y roll-pitch-yaw

Los ángulos de Euler y RPY ofrecen una descripción intuitiva con tres parámetros, pero dependen de la convención y presentan singularidades como el gimbal lock.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.1. Ángulos de Euler y roll-pitch-yaw"]
    A --> N1["7.1.1. Representar orientación con tres ángulos"]
    A --> N2["7.1.2. Roll, pitch y yaw"]
    A --> N3["7.1.3. Singularidad y gimbal lock"]
    A --> N4["7.1.4. Ejemplo y material práctico"]
```


<a id="7-1-1-tres-angulos"></a>

### 7.1.1. Representar orientación con tres ángulos

Una orientación 3D tiene tres grados de libertad, por lo que resulta natural intentar describirla con tres giros consecutivos. Los **ángulos de Euler** representan una orientación mediante una secuencia ordenada de rotaciones elementales.

No existe una única “matriz de Euler”: el resultado depende de:

- qué ejes se eligen;
- en qué orden se aplican;
- si los ejes son fijos (extrínsecos) o móviles (intrínsecos);
- la convención activa o pasiva.

<a id="7-1-2-rpy"></a>

### 7.1.2. Roll, pitch y yaw

En robótica es habitual hablar de:

- **roll**: rotación alrededor de X;
- **pitch**: rotación alrededor de Y;
- **yaw**: rotación alrededor de Z.

En TF2, `setRPY(roll, pitch, yaw)` utiliza rotaciones RPY sobre ejes XYZ fijos. Una secuencia debe documentarse explícitamente en lugar de asumir que todas las bibliotecas usan la misma convención.

<a id="7-1-3-singularidad-gimbal-lock"></a>

### 7.1.3. Singularidad y gimbal lock

Una representación de tres ángulos puede perder un grado de libertad local cuando dos ejes de rotación se alinean. Este fenómeno se conoce como **gimbal lock**. No significa que la orientación física sea singular; significa que esa parametrización concreta deja de ser adecuada en esa configuración.

Por eso los ángulos de Euler son muy cómodos para interfaz humana, pero no siempre son la mejor representación interna para interpolación, integración u optimización.

<a id="7-1-4-ejemplo"></a>

### 7.1.4. Ejemplo y material práctico

Una composición típica puede escribirse, según la convención elegida, como producto de matrices elementales. Lo importante es mantener la convención fija desde el enunciado hasta el código.

**Código del apartado:**

- [01_euler_rpy.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/01_euler_rpy.py) — El programa fija explícitamente la convención $R=R_z(yaw)R_y(pitch)R_x(roll)$, construye la orientación a partir de una tripleta RPY y recupera después los tres ángulos desde la matriz cuando la configuración lo permite. La última parte acerca progresivamente `pitch` a $90^\circ$ y calcula la alineación entre los ejes efectivos asociados a roll y yaw, mostrando que el gimbal lock es una singularidad de la parametrización y no de la orientación física.

![Resultado del apartado 7.1: ángulos de Euler, RPY y gimbal lock](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/01_euler_rpy.png)

> La imagen final corresponde a una configuración con `pitch` muy próximo a $90^\circ$. Los ejes efectivos de roll y yaw aparecen prácticamente alineados, mientras la matriz de rotación sigue representando una orientación perfectamente válida.

[01_euler_rpy.webm](https://github.com/user-attachments/assets/c2664df2-558e-4aa8-932b-1e5739c813f9)

> El vídeo aplica sucesivamente roll, pitch y yaw con la convención documentada, mostrando los frames intermedios y la recuperación numérica de RPY desde la matriz. En la fase final el pitch se acerca a $90^\circ$ y se observa cómo dos ejes pierden independencia local hasta llegar a la situación de gimbal lock.

<a id="7-1-5-ideas-importantes"></a>

### 7.1.5. Ideas importantes

- Los ángulos de Euler y RPY ofrecen una descripción intuitiva con tres parámetros, pero dependen de la convención y presentan singularidades como el gimbal lock.
- Para dominar el subapartado conviene relacionar entre sí **Representar orientación con tres ángulos**, **Roll, pitch y yaw**, **Singularidad y gimbal lock**, **Ejemplo y material práctico**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-1-6-errores-comunes"></a>

### 7.1.6. Errores comunes

- Mezclar convenciones de ejes, signos o secuencias de rotación.
- Suponer que las rotaciones conmutan o ignorar si los ángulos están en grados o radianes.

<a id="7-1-7-mini-resumen"></a>

### 7.1.7. Mini resumen

Los ángulos de Euler y RPY ofrecen una descripción intuitiva con tres parámetros, pero dependen de la convención y presentan singularidades como el gimbal lock.

<a id="7-1-8-conexiones-otros-apartados"></a>

### 7.1.8. Conexiones con otros apartados

- [6.6. Ejemplo numérico completo con varios frames](#6-6-ejemplo-numerico-completo-con-varios-frames) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.2. Eje-ángulo y fórmula de Rodrigues](#7-2-eje-angulo-y-formula-de-rodrigues) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-1-9-relaciones-disciplinas"></a>

### 7.1.9. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-1-10-siguiente-lectura"></a>

### 7.1.10. Siguiente lectura recomendada

Continúa con [7.2. Eje-ángulo y fórmula de Rodrigues](#7-2-eje-angulo-y-formula-de-rodrigues).

<a id="7-2-eje-angulo-y-formula-de-rodrigues"></a>

## 7.2. Eje-ángulo y fórmula de Rodrigues

La representación eje-ángulo describe una rotación mediante un eje unitario y un ángulo, y la fórmula de Rodrigues proporciona el puente directo hacia una matriz de rotación.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.2. Eje-ángulo y fórmula de Rodrigues"]
    A --> N1["7.2.1. Una rotación 3D como eje y ángulo"]
    A --> N2["7.2.2. Matriz antisimétrica del eje"]
    A --> N3["7.2.3. Fórmula de Rodrigues"]
    A --> N4["7.2.4. Vector de rotación"]
```


<a id="7-2-1-teorema-euler"></a>

### 7.2.1. Una rotación 3D como eje y ángulo

Toda rotación propia 3D puede interpretarse como una rotación de ángulo $\theta$ alrededor de un eje unitario $\hat u$:

```math
\hat u=
\begin{bmatrix}u_x\\u_y\\u_z\end{bmatrix},
\qquad
\|\hat u\|=1.
```

La representación eje-ángulo usa cuatro números, pero con la restricción de norma unitaria, por lo que conserva tres grados de libertad efectivos.

<a id="7-2-2-matriz-skew"></a>

### 7.2.2. Matriz antisimétrica del eje

Definimos el operador `hat`:

```math
[\hat u]_\times
=
\begin{bmatrix}
0 & -u_z & u_y\\
u_z & 0 & -u_x\\
-u_y & u_x & 0
\end{bmatrix}.
```

Cumple:

```math
[\hat u]_\times v
=
\hat u\times v.
```

<a id="7-2-3-rodrigues"></a>

### 7.2.3. Fórmula de Rodrigues

La matriz de rotación puede obtenerse mediante:

```math
R
=
I
+
\sin\theta[\hat u]_\times
+
(1-\cos\theta)[\hat u]_\times^2.
```

Una forma equivalente es:

```math
R
=
\cos\theta I
+
(1-\cos\theta)\hat u\hat u^T
+
\sin\theta[\hat u]_\times.
```

OpenCV utiliza esta relación en `cv::Rodrigues` para convertir entre matriz de rotación y vector de rotación.

<a id="7-2-4-vector-de-rotacion"></a>

### 7.2.4. Vector de rotación

Podemos combinar eje y ángulo en:

```math
\phi=\theta\hat u.
```

La dirección de $\phi$ es el eje y su norma es el ángulo. Esta representación compacta conecta directamente con las coordenadas exponenciales de $SO(3)$.

**Código del apartado:**

- [02_eje_angulo_rodrigues.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/02_eje_angulo_rodrigues.py) — El programa define un eje unitario 3D arbitrario $\hat u$, construye su matriz antisimétrica mediante el operador `hat` y calcula $R$ implementando directamente la fórmula de Rodrigues. A medida que crece $\theta$, transforma un vector alrededor del eje y construye simultáneamente el vector de rotación $\phi=\theta\hat u$. Cuando OpenCV está disponible, compara además la matriz obtenida manualmente con `cv2.Rodrigues`.

![Resultado del apartado 7.2: eje-ángulo y fórmula de Rodrigues](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/02_eje_angulo_rodrigues.png)

> La imagen final muestra el eje unitario, el vector original, el vector rotado y el arco seguido durante la rotación. También aparece $\phi=\theta\hat u$, cuya dirección coincide con el eje y cuya norma contiene el ángulo.

[02_eje_angulo_rodrigues.webm](https://github.com/user-attachments/assets/fd367879-1fa4-4c4a-947a-05a3bc51f82b)

> El vídeo mantiene fijo un eje 3D arbitrario mientras incrementa progresivamente el ángulo $\theta$. El vector recorre un arco alrededor de ese eje y, al mismo tiempo, crece el vector de rotación $\phi$. El panel verifica ortogonalidad, determinante y, cuando es posible, la coincidencia con `cv2.Rodrigues`.

<a id="7-2-5-ideas-importantes"></a>

### 7.2.5. Ideas importantes

- La representación eje-ángulo describe una rotación mediante un eje unitario y un ángulo, y la fórmula de Rodrigues proporciona el puente directo hacia una matriz de rotación.
- Para dominar el subapartado conviene relacionar entre sí **Una rotación 3D como eje y ángulo**, **Matriz antisimétrica del eje**, **Fórmula de Rodrigues**, **Vector de rotación**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-2-6-errores-comunes"></a>

### 7.2.6. Errores comunes

- Utilizar un eje no normalizado cuando la fórmula presupone un vector unitario.
- Confundir el vector de rotación con un vector cartesiano ordinario o mezclar grados y radianes.

<a id="7-2-7-mini-resumen"></a>

### 7.2.7. Mini resumen

La representación eje-ángulo describe una rotación mediante un eje unitario y un ángulo, y la fórmula de Rodrigues proporciona el puente directo hacia una matriz de rotación.

<a id="7-2-8-conexiones-otros-apartados"></a>

### 7.2.8. Conexiones con otros apartados

- [7.1. Ángulos de Euler y roll-pitch-yaw](#7-1-angulos-de-euler-y-roll-pitch-yaw) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.3. Cuaterniones](#7-3-cuaterniones) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-2-9-relaciones-disciplinas"></a>

### 7.2.9. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-2-10-siguiente-lectura"></a>

### 7.2.10. Siguiente lectura recomendada

Continúa con [7.3. Cuaterniones](#7-3-cuaterniones).

<a id="7-3-cuaterniones"></a>

## 7.3. Cuaterniones

Un cuaternión unitario representa una orientación 3D sin singularidades de Euler, pero exige normalización y posee la doble representación q y -q para la misma rotación.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.3. Cuaterniones"]
    A --> N1["7.3.1. Definición y cuaternión unitario"]
    A --> N2["7.3.2. Conversión desde eje-ángulo"]
    A --> N3["7.3.3. q y -q representan la misma rotación"]
    A --> N4["7.3.4. Ventajas, normalización e interpolación"]
```


<a id="7-3-1-definicion"></a>

### 7.3.1. Definición y cuaternión unitario

Un cuaternión puede escribirse como:

```math
q=
\begin{bmatrix}
q_x\\q_y\\q_z\\q_w
\end{bmatrix}
```

siguiendo el orden usado habitualmente en mensajes ROS (`x,y,z,w`). Para representar una rotación debe ser unitario:

```math
q_x^2+q_y^2+q_z^2+q_w^2=1.
```

Matemáticamente también es frecuente escribir la parte escalar primero; por eso el orden debe documentarse siempre.

<a id="7-3-2-eje-angulo-a-cuaternion"></a>

### 7.3.2. Conversión desde eje-ángulo

Para eje unitario $\hat u$ y ángulo $\theta$:

```math
q_v
=
\hat u\sin\frac{\theta}{2},
\qquad
q_w
=
\cos\frac{\theta}{2}.
```

Así:

```math
q=
\begin{bmatrix}
\hat u\sin(\theta/2)\\
\cos(\theta/2)
\end{bmatrix}.
```

<a id="7-3-3-doble-cobertura"></a>

### 7.3.3. q y -q representan la misma rotación

Los cuaterniones unitarios tienen **doble cobertura** sobre $SO(3)$:

```math
q\equiv -q
```

en cuanto a la rotación representada. Esto es importante al comparar cuaterniones, interpolar orientaciones o calcular errores: una comparación componente a componente puede indicar una gran diferencia aunque las rotaciones sean idénticas.

<a id="7-3-4-ventajas-y-limitaciones"></a>

### 7.3.4. Ventajas, normalización e interpolación

Los cuaterniones:

- evitan las singularidades de parametrización de Euler;
- usan cuatro números en lugar de nueve;
- son adecuados para composición e interpolación;
- deben mantenerse normalizados;
- no son tan intuitivos para una persona como roll-pitch-yaw.

**Código del apartado:**

- [03_cuaterniones.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/03_cuaterniones.py) — El programa trabaja con cuaterniones unitarios en orden `[x,y,z,w]`, implementa las conversiones matriz ↔ cuaternión y la construcción desde eje-ángulo, y comprueba que $q$ y $-q$ producen exactamente la misma matriz de rotación. Para mostrar su utilidad en interpolación, compara una trayectoria obtenida con SLERP entre dos cuaterniones con otra construida interpolando directamente las componentes RPY.

![Resultado del apartado 7.3: cuaterniones y SLERP](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/03_cuaterniones.png)

> La imagen final compara dos formas de llegar a la misma orientación objetivo: SLERP mediante cuaterniones y una interpolación directa de RPY. El panel también verifica la normalización del cuaternión y la equivalencia geométrica entre $q$ y $-q$.

[03_cuaterniones.webm](https://github.com/user-attachments/assets/fd96fbd1-1bcf-4770-ab6e-bab491c1037f)

> El vídeo parte de dos orientaciones y las convierte a cuaterniones unitarios. A la izquierda se interpola con SLERP y a la derecha se interpolan directamente los ángulos RPY. La fase final muestra que cambiar todos los signos del cuaternión no modifica la matriz de rotación representada.

<a id="7-3-5-ideas-importantes"></a>

### 7.3.5. Ideas importantes

- Un cuaternión unitario representa una orientación 3D sin singularidades de Euler, pero exige normalización y posee la doble representación q y -q para la misma rotación.
- Para dominar el subapartado conviene relacionar entre sí **Definición y cuaternión unitario**, **Conversión desde eje-ángulo**, **q y -q representan la misma rotación**, **Ventajas, normalización e interpolación**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-3-6-errores-comunes"></a>

### 7.3.6. Errores comunes

- Usar cuaterniones no normalizados como orientaciones.
- Comparar q y -q como si representaran orientaciones distintas o mezclar órdenes de componentes entre librerías.

<a id="7-3-7-mini-resumen"></a>

### 7.3.7. Mini resumen

Un cuaternión unitario representa una orientación 3D sin singularidades de Euler, pero exige normalización y posee la doble representación q y -q para la misma rotación.

<a id="7-3-8-conexiones-otros-apartados"></a>

### 7.3.8. Conexiones con otros apartados

- [7.2. Eje-ángulo y fórmula de Rodrigues](#7-2-eje-angulo-y-formula-de-rodrigues) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-3-9-relaciones-disciplinas"></a>

### 7.3.9. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-3-10-siguiente-lectura"></a>

### 7.3.10. Siguiente lectura recomendada

Continúa con [7.4. El grupo SO(3)](#7-4-el-grupo-so3).

<a id="7-4-el-grupo-so3"></a>

## 7.4. El grupo SO(3)

SO(3) es el grupo de matrices de rotación 3D: una variedad no lineal con tres grados de libertad sobre la que composición e inversión permanecen cerradas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.4. El grupo SO(3)"]
    A --> N1["7.4.1. Definición"]
    A --> N2["7.4.2. Nueve entradas, tres grados de libertad"]
    A --> N3["7.4.3. SO(3) no es un espacio vectorial"]
```


<a id="7-4-1-definicion"></a>

### 7.4.1. Definición

El grupo especial ortogonal de dimensión 3 es:

```math
SO(3)
=
\{R\in\mathbb{R}^{3\times3}\mid R^TR=I,\ \det(R)=1\}.
```

No es simplemente “el conjunto de matrices que usamos para rotar”: su estructura de grupo garantiza cierre, identidad, inversa y asociatividad bajo multiplicación.

<a id="7-4-2-tres-grados-libertad"></a>

### 7.4.2. Nueve entradas, tres grados de libertad

Una matriz de rotación contiene nueve componentes, pero las condiciones de ortogonalidad y determinante imponen restricciones. El espacio de orientaciones es tridimensional aunque esté embebido en $\mathbb{R}^9$.

Esta es la razón profunda por la que una matriz de rotación no debe optimizarse tratando sus nueve entradas como variables independientes sin respetar las restricciones.

<a id="7-4-3-no-es-espacio-vectorial"></a>

### 7.4.3. SO(3) no es un espacio vectorial

La suma de dos matrices de rotación no tiene por qué ser una matriz de rotación. Multiplicar una matriz de rotación por un escalar tampoco conserva la pertenencia a $SO(3)$. Por tanto, las herramientas de álgebra lineal euclídea no se pueden aplicar de forma directa a todos los problemas de orientación.

**Código del apartado:**

- [04_grupo_so3.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/04_grupo_so3.py) — El programa construye dos matrices válidas $R_1,R_2\in SO(3)$ y utiliza una función `is_so3` para comprobar sus restricciones. Después verifica el cierre mediante $R_1R_2$, comprueba que la identidad y $R_1^T=R_1^{-1}$ también pertenecen al grupo y, por contraste, muestra que $R_1+R_2$ y $2R_1$ dejan de ser rotaciones válidas.

![Resultado del apartado 7.4: estructura del grupo SO(3)](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/04_grupo_so3.png)

> La imagen final contrapone elementos válidos de $SO(3)$ con operaciones que rompen sus restricciones. Visualmente se aprecia que el producto conserva frames ortonormales, mientras la suma o el escalado deforman las direcciones de los ejes.

[04_grupo_so3.webm](https://github.com/user-attachments/assets/e1def609-6411-4f2c-9d77-fdeee68dfbbb)

> El vídeo construye primero dos orientaciones válidas, comprueba su producto, la identidad y la inversa, y termina mostrando ejemplos obtenidos mediante suma y escalado. El panel indica en cada caso si la matriz continúa perteneciendo a $SO(3)$.

<a id="7-4-4-ideas-importantes"></a>

### 7.4.4. Ideas importantes

- SO(3) es el grupo de matrices de rotación 3D: una variedad no lineal con tres grados de libertad sobre la que composición e inversión permanecen cerradas.
- Para dominar el subapartado conviene relacionar entre sí **Definición**, **Nueve entradas, tres grados de libertad**, **SO(3) no es un espacio vectorial**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-4-5-errores-comunes"></a>

### 7.4.5. Errores comunes

- Tratar directamente SO(3) o SE(3) como espacios vectoriales euclídeos.
- Confundir un incremento local del álgebra de Lie con una pose global del grupo.

<a id="7-4-6-mini-resumen"></a>

### 7.4.6. Mini resumen

SO(3) es el grupo de matrices de rotación 3D: una variedad no lineal con tres grados de libertad sobre la que composición e inversión permanecen cerradas.

<a id="7-4-7-conexiones-otros-apartados"></a>

### 7.4.7. Conexiones con otros apartados

- [7.3. Cuaterniones](#7-3-cuaterniones) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.5. El grupo SE(3)](#7-5-el-grupo-se3) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-4-8-relaciones-disciplinas"></a>

### 7.4.8. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-4-9-siguiente-lectura"></a>

### 7.4.9. Siguiente lectura recomendada

Continúa con [7.5. El grupo SE(3)](#7-5-el-grupo-se3).

<a id="7-5-el-grupo-se3"></a>

## 7.5. El grupo SE(3)

SE(3) reúne rotación y traslación en el grupo de movimientos rígidos 3D y proporciona la estructura algebraica natural para trabajar con poses.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.5. El grupo SE(3)"]
    A --> N1["7.5.1. Definición"]
    A --> N2["7.5.2. Seis grados de libertad"]
    A --> N3["7.5.3. Composición como operación de grupo"]
```


<a id="7-5-1-definicion"></a>

### 7.5.1. Definición

El grupo especial euclídeo 3D está formado por transformaciones rígidas:

```math
SE(3)
=
\left\{
\begin{bmatrix}
R&t\\0&1
\end{bmatrix}
\ \middle|\
R\in SO(3),\ t\in\mathbb{R}^3
\right\}.
```

Representa las configuraciones posibles de un cuerpo rígido en 3D.

<a id="7-5-2-seis-grados-libertad"></a>

### 7.5.2. Seis grados de libertad

$SE(3)$ combina:

- 3 grados de libertad de orientación;
- 3 grados de libertad de traslación.

La matriz tiene 16 entradas, pero la estructura rígida reduce la dimensión real del espacio a 6.

<a id="7-5-3-operacion-de-grupo"></a>

### 7.5.3. Composición como operación de grupo

La multiplicación de dos transformaciones de $SE(3)$ produce otra transformación de $SE(3)$, la identidad pertenece al conjunto y cada transformación tiene una inversa rígida. La matemática de frames que hemos utilizado en el apartado 6 es precisamente la operación de grupo de $SE(3)$.

**Código del apartado:**

- [05_grupo_se3.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/05_grupo_se3.py) — El programa implementa `is_so3` e `is_se3` y construye dos poses rígidas válidas. Comprueba que su composición vuelve a pertenecer a $SE(3)$, que la inversa de una pose sigue dentro del grupo y que la composición con dicha inversa recupera la identidad. También introduce deliberadamente una deformación en el bloque de rotación para mostrar que no toda matriz $4\times4$ pertenece a $SE(3)$.

![Resultado del apartado 7.5: estructura del grupo SE(3)](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/05_grupo_se3.png)

> La imagen final muestra la identidad, una primera pose y la pose resultante de componer dos transformaciones rígidas. El panel resume los seis grados de libertad y verifica automáticamente las condiciones que distinguen una matriz de $SE(3)$ de una matriz $4\times4$ cualquiera.

[05_grupo_se3.webm](https://github.com/user-attachments/assets/a18eb46f-3cdc-4f06-ad4a-ff5de075cf59)

> El vídeo construye progresivamente una pose con orientación y traslación, añade una segunda transformación y muestra que la composición permanece en $SE(3)$. Después comprueba la inversa y termina comparando las poses válidas con una matriz cuyo bloque de rotación ha sido deformado.

<a id="7-5-4-ideas-importantes"></a>

### 7.5.4. Ideas importantes

- SE(3) reúne rotación y traslación en el grupo de movimientos rígidos 3D y proporciona la estructura algebraica natural para trabajar con poses.
- Para dominar el subapartado conviene relacionar entre sí **Definición**, **Seis grados de libertad**, **Composición como operación de grupo**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-5-5-errores-comunes"></a>

### 7.5.5. Errores comunes

- Tratar directamente SO(3) o SE(3) como espacios vectoriales euclídeos.
- Confundir un incremento local del álgebra de Lie con una pose global del grupo.

<a id="7-5-6-mini-resumen"></a>

### 7.5.6. Mini resumen

SE(3) reúne rotación y traslación en el grupo de movimientos rígidos 3D y proporciona la estructura algebraica natural para trabajar con poses.

<a id="7-5-7-conexiones-otros-apartados"></a>

### 7.5.7. Conexiones con otros apartados

- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.6. Álgebras de Lie so(3) y se(3)](#7-6-algebras-de-lie-so3-y-se3) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-5-8-relaciones-disciplinas"></a>

### 7.5.8. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-5-9-siguiente-lectura"></a>

### 7.5.9. Siguiente lectura recomendada

Continúa con [7.6. Álgebras de Lie so(3) y se(3)](#7-6-algebras-de-lie-so3-y-se3).

<a id="7-6-algebras-de-lie-so3-y-se3"></a>

## 7.6. Álgebras de Lie so(3) y se(3)

Las álgebras de Lie so(3) y se(3) ofrecen espacios tangentes locales donde pequeños incrementos de orientación y pose pueden manipularse como vectores.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.6. Álgebras de Lie so(3) y se(3)"]
    A --> N1["7.6.1. Idea intuitiva: un espacio local lineal"]
    A --> N2["7.6.2. so(3), hat y vee"]
    A --> N3["7.6.3. se(3) y vector de seis componentes"]
    A --> N4["7.6.4. Por qué interesa en robótica"]
```


<a id="7-6-1-idea-intuitiva"></a>

### 7.6.1. Idea intuitiva: un espacio local lineal

$SO(3)$ y $SE(3)$ son espacios no lineales. Cerca de la identidad podemos describir pequeños movimientos mediante objetos que viven en espacios lineales asociados llamados **álgebras de Lie**.

Para $SO(3)$ el álgebra es $so(3)$; para $SE(3)$ es $se(3)$.

<a id="7-6-2-so3-hat-vee"></a>

### 7.6.2. so(3), hat y vee

Un vector $\phi\in\mathbb{R}^3$ puede asociarse a una matriz antisimétrica:

```math
\phi^\wedge
=
\begin{bmatrix}
0 & -\phi_z & \phi_y\\
\phi_z & 0 & -\phi_x\\
-\phi_y & \phi_x & 0
\end{bmatrix}
\in so(3).
```

El operador inverso `vee` recupera el vector desde la matriz antisimétrica.

<a id="7-6-3-se3-twist"></a>

### 7.6.3. se(3) y vector de seis componentes

Una perturbación de pose puede representarse con un vector de seis componentes, por ejemplo:

```math
\xi=
\begin{bmatrix}
\rho\\\phi
\end{bmatrix}
\in\mathbb{R}^6,
```

con una parte traslacional $\rho$ y una parte rotacional $\phi$. Su representación matricial pertenece a $se(3)$:

```math
\xi^\wedge
=
\begin{bmatrix}
\phi^\wedge & \rho\\
0 & 0
\end{bmatrix}.
```

La convención de orden puede variar entre textos y librerías; siempre debe documentarse.

<a id="7-6-4-utilidad-en-robotica"></a>

### 7.6.4. Por qué interesa en robótica

Las álgebras de Lie permiten trabajar con errores y pequeños incrementos usando vectores ordinarios, mientras la pose global sigue respetando la geometría de $SO(3)$ o $SE(3)$. Son muy utilizadas en SLAM, odometría visual, fusión sensorial y optimización de poses.

**Código del apartado:**

- [06_algebras_lie.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/06_algebras_lie.py) — El programa parte de un vector local $\phi\in\mathbb{R}^3$ y muestra cómo el operador `hat` lo convierte en la matriz antisimétrica $\phi^\wedge\in so(3)$, verificando la operación inversa `vee`. Después añade una parte traslacional $\rho$ para formar $\xi=[\rho,\phi]\in\mathbb{R}^6$ y construye su representación matricial $\xi^\wedge\in se(3)$. El objetivo se limita al paso entre vectores locales y álgebra, sin aplicar todavía `Exp`.

![Resultado del apartado 7.6: álgebras de Lie so(3) y se(3)](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/06_algebras_lie.png)

> La imagen final representa simultáneamente la parte rotacional $\phi$ y la parte traslacional $\rho$ de un incremento local. El panel muestra sus representaciones mediante `hat` y comprueba que `vee` recupera exactamente las componentes originales.

[06_algebras_lie.webm](https://github.com/user-attachments/assets/8b2268ec-5319-4b61-a6ae-24698128ef3b)

> El vídeo comienza haciendo crecer un vector local $\phi$ y construyendo $\phi^\wedge$ en $so(3)$. Después incorpora $\rho$ para formar el twist $\xi=[\rho,\phi]$ y su matriz en $se(3)$. La animación termina destacando la diferencia entre estas coordenadas lineales locales y una orientación o pose global.

<a id="7-6-5-ideas-importantes"></a>

### 7.6.5. Ideas importantes

- Las álgebras de Lie so(3) y se(3) ofrecen espacios tangentes locales donde pequeños incrementos de orientación y pose pueden manipularse como vectores.
- Para dominar el subapartado conviene relacionar entre sí **Idea intuitiva: un espacio local lineal**, **so(3), hat y vee**, **se(3) y vector de seis componentes**, **Por qué interesa en robótica**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-6-6-errores-comunes"></a>

### 7.6.6. Errores comunes

- Tratar directamente SO(3) o SE(3) como espacios vectoriales euclídeos.
- Confundir un incremento local del álgebra de Lie con una pose global del grupo.

<a id="7-6-7-mini-resumen"></a>

### 7.6.7. Mini resumen

Las álgebras de Lie so(3) y se(3) ofrecen espacios tangentes locales donde pequeños incrementos de orientación y pose pueden manipularse como vectores.

<a id="7-6-8-conexiones-otros-apartados"></a>

### 7.6.8. Conexiones con otros apartados

- [7.5. El grupo SE(3)](#7-5-el-grupo-se3) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.7. Mapas exponencial y logarítmico](#7-7-mapas-exponencial-y-logaritmico) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-6-9-relaciones-disciplinas"></a>

### 7.6.9. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-6-10-siguiente-lectura"></a>

### 7.6.10. Siguiente lectura recomendada

Continúa con [7.7. Mapas exponencial y logarítmico](#7-7-mapas-exponencial-y-logaritmico).

<a id="7-7-mapas-exponencial-y-logaritmico"></a>

## 7.7. Mapas exponencial y logarítmico

Los mapas exponencial y logarítmico conectan las representaciones locales de las álgebras de Lie con las rotaciones y poses de SO(3) y SE(3).

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.7. Mapas exponencial y logarítmico"]
    A --> N1["7.7.1. Exponencial de so(3) a SO(3)"]
    A --> N2["7.7.2. Logaritmo de SO(3) a so(3)"]
    A --> N3["7.7.3. Exponencial de se(3) a SE(3)"]
    A --> N4["7.7.4. Logaritmo y error de pose"]
```


<a id="7-7-1-exp-so3"></a>

### 7.7.1. Exponencial de so(3) a SO(3)

El mapa exponencial lleva una coordenada local de rotación a una matriz de rotación:

```math
R=\mathrm{Exp}(\phi)
=
\exp(\phi^\wedge).
```

Si $\phi=\theta\hat u$, la forma cerrada coincide con Rodrigues:

```math
R
=
I+
\frac{\sin\theta}{\theta}\phi^\wedge
+
\frac{1-\cos\theta}{\theta^2}(\phi^\wedge)^2.
```

Para $\theta$ muy pequeño se utilizan aproximaciones o funciones numéricamente estables.

<a id="7-7-2-log-so3"></a>

### 7.7.2. Logaritmo de SO(3) a so(3)

El mapa logarítmico realiza la operación inversa local:

```math
\phi=\mathrm{Log}(R)^\vee.
```

Convierte una orientación en un vector de rotación útil para expresar errores angulares o incrementos.

<a id="7-7-3-exp-se3"></a>

### 7.7.3. Exponencial de se(3) a SE(3)

Para una pose:

```math
T=\mathrm{Exp}(\xi)=\exp(\xi^\wedge).
```

El bloque de rotación depende de $\mathrm{Exp}(\phi)$ y la traslación no es, en general, simplemente $\rho$ cuando hay rotación simultánea; aparece una matriz Jacobiana asociada a $SO(3)$. En esta hoja es suficiente entender la estructura y su utilidad, dejando las derivaciones avanzadas para materias de estimación/SLAM.

<a id="7-7-4-log-se3"></a>

### 7.7.4. Logaritmo y error de pose

El logaritmo permite convertir una diferencia de poses en un vector local de seis componentes. Conceptualmente:

```math
\xi
=
\mathrm{Log}(T_{error})^\vee.
```

Esto hace posible minimizar errores de pose con algoritmos de optimización que operan sobre vectores.

**Código del apartado:**

- [07_exp_log.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/07_exp_log.py) — El programa implementa `Exp` y `Log` para $SO(3)$ y $SE(3)$, incluyendo la Jacobiana de $SO(3)$ necesaria para relacionar $\rho$ con la traslación durante un movimiento combinado. Divide un incremento $\xi\in se(3)$ en pasos pequeños, acumula sucesivamente $\mathrm{Exp}(\delta\xi)$ sobre la pose y, al finalizar, recupera sus coordenadas locales mediante `Log`. Se comprueba numéricamente tanto $\mathrm{Exp}(\mathrm{Log}(T))\approx T$ como el caso equivalente para $R$.

![Resultado del apartado 7.7: mapas exponencial y logarítmico](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/07_exp_log.png)

> La imagen final muestra la pose obtenida después de acumular pequeños incrementos y la trayectoria recorrida por su origen. El vector asociado a `Log(R)` resume localmente la rotación de la orientación final.

[07_exp_log.webm](https://github.com/user-attachments/assets/a1808c61-6ae7-48f5-8b96-750ef01c1652)

> El vídeo parte de la identidad y aplica repetidamente pequeños incrementos $\mathrm{Exp}(\delta\xi)$. La pose va avanzando y rotando mientras deja una trayectoria continua. En la última fase `Log` recupera un vector local de la pose final y se verifica que volver a aplicar `Exp` reconstruye la misma transformación.

<a id="7-7-5-ideas-importantes"></a>

### 7.7.5. Ideas importantes

- Los mapas exponencial y logarítmico conectan las representaciones locales de las álgebras de Lie con las rotaciones y poses de SO(3) y SE(3).
- Para dominar el subapartado conviene relacionar entre sí **Exponencial de so(3) a SO(3)**, **Logaritmo de SO(3) a so(3)**, **Exponencial de se(3) a SE(3)**, **Logaritmo y error de pose**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-7-6-errores-comunes"></a>

### 7.7.6. Errores comunes

- Tratar directamente SO(3) o SE(3) como espacios vectoriales euclídeos.
- Confundir un incremento local del álgebra de Lie con una pose global del grupo.

<a id="7-7-7-mini-resumen"></a>

### 7.7.7. Mini resumen

Los mapas exponencial y logarítmico conectan las representaciones locales de las álgebras de Lie con las rotaciones y poses de SO(3) y SE(3).

<a id="7-7-8-conexiones-otros-apartados"></a>

### 7.7.8. Conexiones con otros apartados

- [7.6. Álgebras de Lie so(3) y se(3)](#7-6-algebras-de-lie-so3-y-se3) — aporta el contexto inmediatamente anterior para entender este concepto.
- [7.8. Comparación y conversiones entre representaciones](#7-8-comparacion-y-conversiones-entre-representaciones) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-7-9-relaciones-disciplinas"></a>

### 7.7.9. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-7-10-siguiente-lectura"></a>

### 7.7.10. Siguiente lectura recomendada

Continúa con [7.8. Comparación y conversiones entre representaciones](#7-8-comparacion-y-conversiones-entre-representaciones).

<a id="7-8-comparacion-y-conversiones-entre-representaciones"></a>

## 7.8. Comparación y conversiones entre representaciones

No existe una representación universalmente mejor: matrices, Euler, eje-ángulo, cuaterniones y coordenadas de Lie tienen ventajas distintas según cálculo, almacenamiento, interpolación u optimización.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["7.8. Comparación y conversiones entre representaciones"]
    A --> N1["7.8.1. Comparación conceptual"]
    A --> N2["7.8.2. Cadena de conversiones"]
    A --> N3["7.8.3. Qué representación elegir"]
```


<a id="7-8-1-tabla"></a>

### 7.8.1. Comparación conceptual

| Representación | Parámetros almacenados | Ventaja principal | Precaución principal |
|---|---:|---|---|
| Matriz $R$ | 9 | Composición directa y geometría clara | Redundante; debe permanecer ortogonal |
| Euler / RPY | 3 | Muy interpretable | Singularidades y convenciones |
| Eje-ángulo | 4 con restricción | Intuición geométrica | Ambigüedades de eje/ángulo |
| Vector de rotación | 3 | Compacto y útil en optimización | Singularidades de representación global |
| Cuaternión | 4 con norma 1 | Sin gimbal lock, buena interpolación | $q$ y $-q$ equivalentes; normalización |
| $SO(3)$ | matriz restringida | Modelo matemático correcto de orientación | No es un espacio vectorial |
| $SE(3)$ | matriz $4\times4$ restringida | Pose completa y composición de frames | Redundante respecto a 6 DoF |
| $so(3)$ / $se(3)$ | 3 / 6 localmente | Errores e incrementos lineales locales | Representación local, no pose global directa |

<a id="7-8-2-cadena-de-conversion"></a>

### 7.8.2. Cadena de conversiones

Una implementación real debería poder recorrer rutas como:

```text
RPY ↔ matriz R ↔ cuaternión
             ↕
       eje-ángulo / rotvec
             ↕
          so(3)
```

Y para pose:

```text
(R, t) ↔ T ∈ SE(3) ↔ ξ ∈ se(3) localmente
```

<a id="7-8-3-criterio-de-eleccion"></a>

### 7.8.3. Qué representación elegir

- **Para visualizar o introducir valores manualmente:** RPY puede ser cómodo.
- **Para comunicar orientaciones en ROS:** cuaterniones son habituales.
- **Para componer frames:** matrices homogéneas son muy claras.
- **Para optimización y estimación:** coordenadas locales en Lie son frecuentes.
- **Para visión con OpenCV:** vectores de Rodrigues aparecen en calibración y `solvePnP`.

**Código del apartado:**

- [08_conversiones_representaciones.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/07_representaciones/08_conversiones_representaciones.py) — El programa utiliza una única orientación de referencia y la expresa sucesivamente como RPY, matriz $R$, cuaternión `[x,y,z,w]`, eje-ángulo y vector de rotación $\phi=\mathrm{Log}(R)$. Cada representación reconstruye la misma matriz y el código calcula los errores numéricos correspondientes. Finalmente añade una traslación para formar una pose $T\in SE(3)$ y obtiene su coordenada local $\xi=[\rho,\phi]$, comprobando la relación $t=J(\phi)\rho$.

![Resultado del apartado 7.8: conversiones entre representaciones](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/07_representaciones/08_conversiones_representaciones.png)

> La imagen final reúne varias representaciones de una misma orientación y una pose completa. Los diferentes frames dibujados coinciden geométricamente aunque sus parámetros almacenados sean distintos, reforzando que son formas diferentes de describir el mismo objeto matemático.

[08_conversiones_representaciones.webm](https://github.com/user-attachments/assets/b636767b-1d75-47e7-a549-ada209b65e57)

> El vídeo parte de RPY, construye la matriz de rotación y añade progresivamente el cuaternión y la representación eje-ángulo/rotvec. Después extiende la orientación con una traslación para formar $T\in SE(3)$ y muestra su coordenada local $\xi\in se(3)$, verificando que todas las conversiones reconstruyen la misma orientación o pose.

---

<a id="7-8-4-ideas-importantes"></a>

### 7.8.4. Ideas importantes

- No existe una representación universalmente mejor: matrices, Euler, eje-ángulo, cuaterniones y coordenadas de Lie tienen ventajas distintas según cálculo, almacenamiento, interpolación u optimización.
- Para dominar el subapartado conviene relacionar entre sí **Comparación conceptual**, **Cadena de conversiones**, **Qué representación elegir**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="7-8-5-errores-comunes"></a>

### 7.8.5. Errores comunes

- Aplicar la fórmula sin identificar primero qué representa cada matriz y cada vector.
- Cambiar de convención a mitad del cálculo sin hacerlo explícito.

<a id="7-8-6-mini-resumen"></a>

### 7.8.6. Mini resumen

No existe una representación universalmente mejor: matrices, Euler, eje-ángulo, cuaterniones y coordenadas de Lie tienen ventajas distintas según cálculo, almacenamiento, interpolación u optimización.

<a id="7-8-7-conexiones-otros-apartados"></a>

### 7.8.7. Conexiones con otros apartados

- [7.7. Mapas exponencial y logarítmico](#7-7-mapas-exponencial-y-logaritmico) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.1. Transformación euclídea o rígida](#8-1-transformacion-euclidea-o-rigida) — continúa la progresión conceptual a partir de este resultado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="7-8-8-relaciones-disciplinas"></a>

### 7.8.8. Posibles relaciones con otras disciplinas

- [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) — los errores de orientación y pose se expresan a menudo con coordenadas locales.
- [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) — la optimización de Graph SLAM utiliza SO(3), SE(3) y perturbaciones en álgebras de Lie.

<a id="7-8-9-siguiente-lectura"></a>

### 7.8.9. Siguiente lectura recomendada

Continúa con [7.9. Mini resumen del apartado 7](#sec-7-mini-resumen).

<a id="sec-7-mini-resumen"></a>

## 7.9. Mini resumen del apartado 7

Las orientaciones y poses pueden representarse con Euler/RPY, eje-ángulo, cuaterniones, matrices o coordenadas de Lie. SO(3) y SE(3) explican la estructura común y los mapas exp/log permiten conectar representaciones globales con incrementos locales útiles en optimización.

### 7.9.1. Ideas fundamentales

- [7.1. Ángulos de Euler y roll-pitch-yaw](#7-1-angulos-de-euler-y-roll-pitch-yaw) — Los ángulos de Euler y RPY ofrecen una descripción intuitiva con tres parámetros, pero dependen de la convención y presentan singularidades como el gimbal lock.
- [7.2. Eje-ángulo y fórmula de Rodrigues](#7-2-eje-angulo-y-formula-de-rodrigues) — La representación eje-ángulo describe una rotación mediante un eje unitario y un ángulo, y la fórmula de Rodrigues proporciona el puente directo hacia una matriz de rotación.
- [7.3. Cuaterniones](#7-3-cuaterniones) — Un cuaternión unitario representa una orientación 3D sin singularidades de Euler, pero exige normalización y posee la doble representación q y -q para la misma rotación.
- [7.4. El grupo SO(3)](#7-4-el-grupo-so3) — SO(3) es el grupo de matrices de rotación 3D: una variedad no lineal con tres grados de libertad sobre la que composición e inversión permanecen cerradas.
- [7.5. El grupo SE(3)](#7-5-el-grupo-se3) — SE(3) reúne rotación y traslación en el grupo de movimientos rígidos 3D y proporciona la estructura algebraica natural para trabajar con poses.
- [7.6. Álgebras de Lie so(3) y se(3)](#7-6-algebras-de-lie-so3-y-se3) — Las álgebras de Lie so(3) y se(3) ofrecen espacios tangentes locales donde pequeños incrementos de orientación y pose pueden manipularse como vectores.
- [7.7. Mapas exponencial y logarítmico](#7-7-mapas-exponencial-y-logaritmico) — Los mapas exponencial y logarítmico conectan las representaciones locales de las álgebras de Lie con las rotaciones y poses de SO(3) y SE(3).
- [7.8. Comparación y conversiones entre representaciones](#7-8-comparacion-y-conversiones-entre-representaciones) — No existe una representación universalmente mejor: matrices, Euler, eje-ángulo, cuaterniones y coordenadas de Lie tienen ventajas distintas según cálculo, almacenamiento, interpolación u optimización.

### 7.9.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [8.1. Transformación euclídea o rígida](#8-1-transformacion-euclidea-o-rigida). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="8-familias-de-transformaciones-geometricas"></a>

# 8. Familias de transformaciones geométricas

La versión original terminaba comparando transformaciones euclídeas, similitudes, afinidades y homografías. Esa parte se conserva y se amplía aquí, diferenciando qué parámetros permite cada familia y, sobre todo, qué propiedades geométricas conserva. Esto ayuda a no confundir una pose rígida de un robot con una transformación de imagen que puede deformar la geometría.

## Bibliografía y enlaces de interés

- [OpenCV — Geometric Transformations of Images](https://docs.opencv.org/4.10.0/dd/d52/tutorial_js_geometric_transformations.html) — escalado, afinidades y transformaciones de perspectiva.
- [OpenCV — Basic concepts of the homography](https://docs.opencv.org/4.11.0/d9/dab/tutorial_homography.html) — teoría, grados de libertad y aplicaciones de homografías.
- [OpenCV — Camera Calibration and 3D Reconstruction](https://docs.opencv.org/4.11.0/d9/d0c/group__calib3d.html) — relación entre pose, Rodrigues, proyección y geometría de cámara.
- [Modern Robotics — Homogeneous Transformation Matrices](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/) — referencia para transformaciones rígidas en $SE(3)$.

## 🧠 Mapa del apartado 8

```mermaid
flowchart LR
    A["8. Familias geométricas"] --> B["8.1. Euclídea"]
    A --> C["8.2. Similitud"]
    A --> D["8.3. Afín"]
    A --> E["8.4. Proyectiva / homografía"]
    A --> F["8.5. DoF e invariantes"]
    A --> G["8.6. Visión por computador"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-1-transformacion-euclidea-o-rigida" "Ir a 8.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-2-transformacion-de-similitud" "Ir a 8.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-3-transformacion-afin" "Ir a 8.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-4-transformacion-proyectiva-y-homografia" "Ir a 8.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-5-grados-de-libertad-e-invariantes-geometricos" "Ir a 8.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#8-6-relacion-con-vision-por-computador" "Ir a 8.6"
```

<a id="8-1-transformacion-euclidea-o-rigida"></a>

## 8.1. Transformación euclídea o rígida

Una transformación euclídea o rígida conserva distancias y ángulos y representa movimientos físicos formados únicamente por rotación y traslación.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.1. Transformación euclídea o rígida"]
    A --> N1["8.1.1. Definición"]
    A --> N2["8.1.2. Qué conserva"]
    A --> N3["8.1.3. Ejemplo 2D"]
```


<a id="8-1-1-definicion"></a>

### 8.1.1. Definición

Una transformación rígida combina únicamente rotación y traslación. En 2D:

```math
H=
\begin{bmatrix}
R & t\\
0 & 1
\end{bmatrix},
\qquad R\in SO(2).
```

En 3D:

```math
T=
\begin{bmatrix}
R & t\\
0 & 1
\end{bmatrix},
\qquad R\in SO(3).
```

<a id="8-1-2-propiedades-conservadas"></a>

### 8.1.2. Qué conserva

Una transformación rígida conserva:

- distancias;
- ángulos;
- longitudes;
- forma;
- orientación dextrógira si $R\in SO(n)$.

Es la familia adecuada para describir el movimiento ideal de un cuerpo rígido, un robot o un sensor.

<a id="8-1-3-ejemplo"></a>

### 8.1.3. Ejemplo 2D

Para una rotación activa de $-90^\circ$ y una traslación $t=[3,2]^T$:

```math
H=
\begin{bmatrix}
0 & 1 & 3\\
-1 & 0 & 2\\
0 & 0 & 1
\end{bmatrix}.
```

Aplicada a un punto, la figura cambia de pose pero no se deforma.

**Código del apartado:**

- [01_transformacion_rigida.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/01_transformacion_rigida.py) — El programa reproduce el ejemplo de este subapartado aplicando progresivamente una rotación activa de $-90^\circ$ y una traslación $t=[3,2]^T$ a una figura 2D. Durante todo el movimiento calcula dos longitudes y un ángulo interno antes y después de transformar la figura, verificando que una transformación rígida modifica la pose pero conserva distancias, longitudes y ángulos.

![Resultado del apartado 8.1: transformación euclídea o rígida](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/01_transformacion_rigida.png)

> La imagen final superpone la figura original y la figura transformada junto con los frames inicial y final. El panel numérico muestra que las longitudes y el ángulo seleccionados mantienen exactamente sus valores después de aplicar la transformación rígida.

[01_transformacion_rigida.webm](https://github.com/user-attachments/assets/35f9634f-a646-4d48-b93b-709350d01163)

> El vídeo parte de la configuración inicial y aplica gradualmente la rotación de $-90^\circ$ y la traslación $[3,2]^T$. La figura cambia de posición y orientación sin deformarse, mientras las comprobaciones de longitudes, ángulo y determinante permanecen consistentes con una transformación rígida.

<a id="8-1-4-ideas-importantes"></a>

### 8.1.4. Ideas importantes

- Una transformación euclídea o rígida conserva distancias y ángulos y representa movimientos físicos formados únicamente por rotación y traslación.
- Para dominar el subapartado conviene relacionar entre sí **Definición**, **Qué conserva**, **Ejemplo 2D**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-1-5-errores-comunes"></a>

### 8.1.5. Errores comunes

- Elegir una familia con más grados de libertad de los necesarios y perder restricciones geométricas útiles.
- Confundir una transformación de imagen afín/proyectiva con un movimiento rígido 3D.

<a id="8-1-6-mini-resumen"></a>

### 8.1.6. Mini resumen

Una transformación euclídea o rígida conserva distancias y ángulos y representa movimientos físicos formados únicamente por rotación y traslación.

<a id="8-1-7-conexiones-otros-apartados"></a>

### 8.1.7. Conexiones con otros apartados

- [7.8. Comparación y conversiones entre representaciones](#7-8-comparacion-y-conversiones-entre-representaciones) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.2. Transformación de similitud](#8-2-transformacion-de-similitud) — continúa la progresión conceptual a partir de este resultado.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="8-1-8-relaciones-disciplinas"></a>

### 8.1.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-1-9-siguiente-lectura"></a>

### 8.1.9. Siguiente lectura recomendada

Continúa con [8.2. Transformación de similitud](#8-2-transformacion-de-similitud).

<a id="8-2-transformacion-de-similitud"></a>

## 8.2. Transformación de similitud

Una similitud añade una escala global a un movimiento euclídeo: conserva ángulos y proporciones, pero no las distancias absolutas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.2. Transformación de similitud"]
    A --> N1["8.2.1. Definición"]
    A --> N2["8.2.2. Propiedades conservadas"]
    A --> N3["8.2.3. Ejemplo"]
```


<a id="8-2-1-definicion"></a>

### 8.2.1. Definición

Una similitud añade un escalado uniforme $s$ a una transformación rígida:

```math
p'=sRp+t.
```

En 2D homogéneo:

```math
H=
\begin{bmatrix}
sR & t\\
0 & 1
\end{bmatrix}.
```

<a id="8-2-2-propiedades"></a>

### 8.2.2. Propiedades conservadas

Conserva:

- ángulos;
- forma;
- razones de longitudes.

No conserva las distancias absolutas cuando $s\neq1$.

<a id="8-2-3-ejemplo"></a>

### 8.2.3. Ejemplo

Si $s=2$, una figura duplica todas sus longitudes, puede rotarse y trasladarse, pero sus ángulos internos no cambian. Esta familia aparece cuando dos reconstrucciones o mapas tienen la misma geometría salvo una escala global.

**Código del apartado:**

- [02_similitud.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/02_similitud.py) — El programa compara simultáneamente una transformación rígida y una similitud aplicadas a dos copias de la misma figura. En ambas se utiliza la misma idea de rotación y traslación, pero en la similitud el factor uniforme $s$ aumenta progresivamente desde $1$ hasta $2$. El código mide un lado y un ángulo interno para mostrar que las longitudes absolutas cambian con $s$, mientras los ángulos y la forma se conservan.

![Resultado del apartado 8.2: transformación de similitud](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/02_similitud.png)

> La imagen final muestra una copia sometida a una transformación rígida y otra a una similitud con $s=2$. La segunda conserva la misma forma y los mismos ángulos, pero sus longitudes aparecen duplicadas.

[02_similitud.webm](https://github.com/user-attachments/assets/5d7e8ba9-f99b-4c30-85ab-c22c562ba231)

> El vídeo parte de dos figuras iguales y aumenta de forma progresiva la rotación y el factor de escala. La comparación permite observar que la transformación rígida mantiene el tamaño, mientras la similitud escala todas las direcciones por igual sin alterar los ángulos ni las proporciones de la figura.

<a id="8-2-4-ideas-importantes"></a>

### 8.2.4. Ideas importantes

- Una similitud añade una escala global a un movimiento euclídeo: conserva ángulos y proporciones, pero no las distancias absolutas.
- Para dominar el subapartado conviene relacionar entre sí **Definición**, **Propiedades conservadas**, **Ejemplo**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-2-5-errores-comunes"></a>

### 8.2.5. Errores comunes

- Elegir una familia con más grados de libertad de los necesarios y perder restricciones geométricas útiles.
- Confundir una transformación de imagen afín/proyectiva con un movimiento rígido 3D.

<a id="8-2-6-mini-resumen"></a>

### 8.2.6. Mini resumen

Una similitud añade una escala global a un movimiento euclídeo: conserva ángulos y proporciones, pero no las distancias absolutas.

<a id="8-2-7-conexiones-otros-apartados"></a>

### 8.2.7. Conexiones con otros apartados

- [8.1. Transformación euclídea o rígida](#8-1-transformacion-euclidea-o-rigida) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.3. Transformación afín](#8-3-transformacion-afin) — continúa la progresión conceptual a partir de este resultado.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="8-2-8-relaciones-disciplinas"></a>

### 8.2.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-2-9-siguiente-lectura"></a>

### 8.2.9. Siguiente lectura recomendada

Continúa con [8.3. Transformación afín](#8-3-transformacion-afin).

<a id="8-3-transformacion-afin"></a>

## 8.3. Transformación afín

Una transformación afín permite una parte lineal general más una traslación, conserva rectas y paralelismo y puede incluir escalado no uniforme y cizallamiento.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.3. Transformación afín"]
    A --> N1["8.3.1. Forma general"]
    A --> N2["8.3.2. Qué puede representar"]
    A --> N3["8.3.3. Ejemplo de cizalla"]
```


<a id="8-3-1-forma-general"></a>

### 8.3.1. Forma general

En 2D:

```math
H_{afin}=
\begin{bmatrix}
a & b & t_x\\
c & d & t_y\\
0 & 0 & 1
\end{bmatrix}.
```

Equivale a:

```math
p'=Ap+t
```

con una matriz $A$ general no singular si queremos una afinidad invertible.

<a id="8-3-2-que-puede-representar"></a>

### 8.3.2. Qué puede representar

Una transformación afín puede incluir:

- rotación;
- traslación;
- escalado uniforme y no uniforme;
- reflexión;
- cizallamiento;
- combinaciones de las anteriores.

Conserva rectas y paralelismo, pero no necesariamente ángulos ni distancias.

<a id="8-3-3-ejemplo-cizalla"></a>

### 8.3.3. Ejemplo de cizalla

La cizalla horizontal de la versión original:

```math
H=
\begin{bmatrix}
1 & k & 0\\
0 & 1 & 0\\
0 & 0 & 1
\end{bmatrix}
```

produce:

```math
x'=x+ky,
\qquad y'=y.
```

Para $k=2$ y $p=[1,3,1]^T$ obtenemos $[7,3,1]^T$.

**Código del apartado:**

- [03_transformacion_afin.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/03_transformacion_afin.py) — El programa comienza con una cuadrícula cartesiana y anima una cizalla horizontal hasta $k=2$, reproduciendo exactamente el ejemplo $[1,3]^T\rightarrow[7,3]^T$. Después amplía la transformación a una afinidad general que combina cizalla, escalado no uniforme y rotación. Durante la demo se comprueba que las rectas y el paralelismo se conservan, mientras el ángulo entre dos direcciones inicialmente perpendiculares y sus longitudes pueden cambiar.

![Resultado del apartado 8.3: transformación afín](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/03_transformacion_afin.png)

> La imagen final muestra una cuadrícula transformada por una afinidad general. Las familias de líneas continúan siendo rectas y paralelas entre sí, aunque la cuadrícula ya no conserva la geometría métrica original.

[03_transformacion_afin.webm](https://github.com/user-attachments/assets/ec8f6cb5-1b60-4ddb-9471-34bfd23e0767)

> El vídeo parte de la identidad, introduce progresivamente la cizalla $x'=x+ky$ hasta $k=2$ y verifica el punto del ejemplo. Después añade escalado no uniforme y rotación, mostrando cómo la cuadrícula se deforma sin perder rectas ni paralelismo.

<a id="8-3-4-ideas-importantes"></a>

### 8.3.4. Ideas importantes

- Una transformación afín permite una parte lineal general más una traslación, conserva rectas y paralelismo y puede incluir escalado no uniforme y cizallamiento.
- Para dominar el subapartado conviene relacionar entre sí **Forma general**, **Qué puede representar**, **Ejemplo de cizalla**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-3-5-errores-comunes"></a>

### 8.3.5. Errores comunes

- Elegir una familia con más grados de libertad de los necesarios y perder restricciones geométricas útiles.
- Confundir una transformación de imagen afín/proyectiva con un movimiento rígido 3D.

<a id="8-3-6-mini-resumen"></a>

### 8.3.6. Mini resumen

Una transformación afín permite una parte lineal general más una traslación, conserva rectas y paralelismo y puede incluir escalado no uniforme y cizallamiento.

<a id="8-3-7-conexiones-otros-apartados"></a>

### 8.3.7. Conexiones con otros apartados

- [8.2. Transformación de similitud](#8-2-transformacion-de-similitud) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.4. Transformación proyectiva y homografía](#8-4-transformacion-proyectiva-y-homografia) — continúa la progresión conceptual a partir de este resultado.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="8-3-8-relaciones-disciplinas"></a>

### 8.3.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-3-9-siguiente-lectura"></a>

### 8.3.9. Siguiente lectura recomendada

Continúa con [8.4. Transformación proyectiva y homografía](#8-4-transformacion-proyectiva-y-homografia).

<a id="8-4-transformacion-proyectiva-y-homografia"></a>

## 8.4. Transformación proyectiva y homografía

Una transformación proyectiva u homografía actúa sobre coordenadas homogéneas, conserva incidencia pero no paralelismo ni distancias y se define salvo un factor de escala.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.4. Transformación proyectiva y homografía"]
    A --> N1["8.4.1. Matriz homogénea proyectiva 2D"]
    A --> N2["8.4.2. División por la coordenada homogénea"]
    A --> N3["8.4.3. Ocho grados de libertad"]
    A --> N4["8.4.4. Ejemplo numérico"]
```


<a id="8-4-1-matriz-general"></a>

### 8.4.1. Matriz homogénea proyectiva 2D

Una homografía plana se representa mediante una matriz $3\times3$ no singular, definida salvo escala:

```math
H=
\begin{bmatrix}
h_{11} & h_{12} & h_{13}\\
h_{21} & h_{22} & h_{23}\\
h_{31} & h_{32} & h_{33}
\end{bmatrix}.
```

Para un punto homogéneo:

```math
\tilde p'=H\tilde p.
```

<a id="8-4-2-division-por-w"></a>

### 8.4.2. División por la coordenada homogénea

El resultado intermedio es:

```math
\tilde p'
=
\begin{bmatrix}x'\\y'\\w'\end{bmatrix}.
```

Las coordenadas cartesianas son:

```math
x=\frac{x'}{w'},
\qquad
y=\frac{y'}{w'}.
```

A diferencia de una afinidad, $w'$ puede depender de la posición inicial. Esa dependencia produce efectos de perspectiva.

<a id="8-4-3-grados-libertad"></a>

### 8.4.3. Ocho grados de libertad

Una matriz $3\times3$ tiene nueve entradas, pero $H$ y $\lambda H$ representan la misma homografía para $\lambda\neq0$. Por eso una homografía 2D general tiene ocho grados de libertad.

<a id="8-4-4-ejemplo-numerico"></a>

### 8.4.4. Ejemplo numérico

Conservando el ejemplo original:

```math
H=
\begin{bmatrix}
1 & 0 & 0\\
0 & 1 & 0\\
0.1 & 0 & 1
\end{bmatrix},
\qquad
\tilde p=
\begin{bmatrix}10\\5\\1\end{bmatrix}.
```

Entonces:

```math
H\tilde p=
\begin{bmatrix}10\\5\\2\end{bmatrix}.
```

Después de normalizar:

```math
p'=
\begin{bmatrix}5\\2.5\end{bmatrix}.
```

**Código del apartado:**

- [04_homografia.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/04_homografia.py) — El programa aplica a una cuadrícula una homografía cuya componente proyectiva aumenta progresivamente desde $h_{31}=0$ hasta $0.1$. Para cada punto calcula primero $H\tilde p$, conserva explícitamente el valor intermedio $w'$ y solo después realiza la división homogénea. También reproduce exactamente el ejemplo $[10,5,1]^T\rightarrow[10,5,2]^T\rightarrow[5,2.5]^T$ y muestra cómo el paralelismo puede perderse al aparecer un punto de fuga.

![Resultado del apartado 8.4: transformación proyectiva y homografía](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/04_homografia.png)

> La imagen final muestra la cuadrícula después de introducir perspectiva. Las rectas se mantienen como rectas, pero una familia que originalmente era paralela converge visualmente hacia un punto de fuga; el panel muestra además el valor de $w'$ y la normalización del ejemplo numérico.

[04_homografia.webm](https://github.com/user-attachments/assets/b4b1ab13-cfc9-491c-9cae-b0b7609aaa22)

> El vídeo comienza con $h_{31}=0$, donde $w'=1$ y no aparece perspectiva. A medida que aumenta la componente proyectiva, $w'$ pasa a depender de la posición y la división final comprime de forma diferente cada punto, haciendo converger visualmente líneas antes paralelas.

<a id="8-4-5-ideas-importantes"></a>

### 8.4.5. Ideas importantes

- Una transformación proyectiva u homografía actúa sobre coordenadas homogéneas, conserva incidencia pero no paralelismo ni distancias y se define salvo un factor de escala.
- Para dominar el subapartado conviene relacionar entre sí **Matriz homogénea proyectiva 2D**, **División por la coordenada homogénea**, **Ocho grados de libertad**, **Ejemplo numérico**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-4-6-errores-comunes"></a>

### 8.4.6. Errores comunes

- Olvidar el papel de la coordenada w al distinguir puntos y direcciones.
- Normalizar automáticamente un vector homogéneo sin comprobar si w es cero o si se trata de una dirección.

<a id="8-4-7-mini-resumen"></a>

### 8.4.7. Mini resumen

Una transformación proyectiva u homografía actúa sobre coordenadas homogéneas, conserva incidencia pero no paralelismo ni distancias y se define salvo un factor de escala.

<a id="8-4-8-conexiones-otros-apartados"></a>

### 8.4.8. Conexiones con otros apartados

- [8.3. Transformación afín](#8-3-transformacion-afin) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.5. Grados de libertad e invariantes geométricos](#8-5-grados-de-libertad-e-invariantes-geometricos) — continúa la progresión conceptual a partir de este resultado.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="8-4-9-relaciones-disciplinas"></a>

### 8.4.9. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-4-10-siguiente-lectura"></a>

### 8.4.10. Siguiente lectura recomendada

Continúa con [8.5. Grados de libertad e invariantes geométricos](#8-5-grados-de-libertad-e-invariantes-geometricos).

<a id="8-5-grados-de-libertad-e-invariantes-geometricos"></a>

## 8.5. Grados de libertad e invariantes geométricos

Los grados de libertad y los invariantes permiten elegir la familia geométrica mínima capaz de explicar los datos sin introducir parámetros innecesarios.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.5. Grados de libertad e invariantes geométricos"]
    A --> N1["8.5.1. Tabla comparativa 2D"]
    A --> N2["8.5.2. Jerarquía de familias"]
    A --> N3["8.5.3. Elegir el modelo mínimo suficiente"]
```


<a id="8-5-1-tabla-comparativa"></a>

### 8.5.1. Tabla comparativa 2D

| Familia | Grados de libertad típicos | Conserva rectas | Paralelismo | Ángulos | Distancias |
|---|---:|---|---|---|---|
| Rígida | 3 | Sí | Sí | Sí | Sí |
| Similitud | 4 | Sí | Sí | Sí | No, salvo escala 1 |
| Afín | 6 | Sí | Sí | No | No |
| Homografía | 8 | Sí | No necesariamente | No | No |

Los grados de libertad indicados corresponden al caso plano estándar.

<a id="8-5-2-jerarquia"></a>

### 8.5.2. Jerarquía de familias

Conceptualmente:

```text
Rígida ⊂ Similitud ⊂ Afín ⊂ Proyectiva
```

Cada familia más general puede representar más deformaciones, pero conserva menos estructura geométrica.

<a id="8-5-3-eleccion-segun-problema"></a>

### 8.5.3. Elegir el modelo mínimo suficiente

Si un robot rígido cambia de pose, una homografía es innecesariamente general. Si queremos corregir la perspectiva de una superficie plana en una imagen, una transformación rígida 2D no será suficiente. Elegir la familia correcta reduce ambigüedad y mantiene interpretables los parámetros.

**Código del apartado:**

- [05_dof_invariantes.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/05_dof_invariantes.py) — El programa coloca cuatro copias de una misma figura y aplica simultáneamente una transformación rígida, una similitud, una afinidad y una homografía. Junto a cada caso muestra sus grados de libertad típicos en 2D —$3$, $4$, $6$ y $8$— y resume qué invariantes conserva. La comparación termina haciendo visible la jerarquía `Rígida ⊂ Similitud ⊂ Afín ⊂ Proyectiva`.

![Resultado del apartado 8.5: grados de libertad e invariantes geométricos](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/05_dof_invariantes.png)

> La imagen final permite comparar de un vistazo las cuatro familias sobre la misma geometría inicial. Al aumentar los grados de libertad aparecen deformaciones más generales y, al mismo tiempo, se conservan menos propiedades geométricas.

[05_dof_invariantes.webm](https://github.com/user-attachments/assets/a9eb0bc3-da3a-4f52-8d6e-168b3f141c91)

> El vídeo parte de cuatro figuras idénticas y aumenta simultáneamente la transformación de cada familia. La rígida conserva la geometría completa, la similitud añade escala uniforme, la afinidad introduce deformación no métrica y la proyectiva añade perspectiva, reforzando la elección del modelo mínimo suficiente.

<a id="8-5-4-ideas-importantes"></a>

### 8.5.4. Ideas importantes

- Los grados de libertad y los invariantes permiten elegir la familia geométrica mínima capaz de explicar los datos sin introducir parámetros innecesarios.
- Para dominar el subapartado conviene relacionar entre sí **Tabla comparativa 2D**, **Jerarquía de familias**, **Elegir el modelo mínimo suficiente**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-5-5-errores-comunes"></a>

### 8.5.5. Errores comunes

- Elegir una familia con más grados de libertad de los necesarios y perder restricciones geométricas útiles.
- Confundir una transformación de imagen afín/proyectiva con un movimiento rígido 3D.

<a id="8-5-6-mini-resumen"></a>

### 8.5.6. Mini resumen

Los grados de libertad y los invariantes permiten elegir la familia geométrica mínima capaz de explicar los datos sin introducir parámetros innecesarios.

<a id="8-5-7-conexiones-otros-apartados"></a>

### 8.5.7. Conexiones con otros apartados

- [8.4. Transformación proyectiva y homografía](#8-4-transformacion-proyectiva-y-homografia) — aporta el contexto inmediatamente anterior para entender este concepto.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — continúa la progresión conceptual a partir de este resultado.

<a id="8-5-8-relaciones-disciplinas"></a>

### 8.5.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-5-9-siguiente-lectura"></a>

### 8.5.9. Siguiente lectura recomendada

Continúa con [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador).

<a id="8-6-relacion-con-vision-por-computador"></a>

## 8.6. Relación con visión por computador

La visión por computador utiliza simultáneamente poses rígidas, proyecciones y homografías; distinguirlas evita interpretar una transformación de imagen como si fuera una pose 3D.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["8.6. Relación con visión por computador"]
    A --> N1["8.6.1. De world a cámara"]
    A --> N2["8.6.2. Homografía entre planos"]
    A --> N3["8.6.3. No confundir una homografía con una pose SE(3)"]
```


<a id="8-6-1-pose-y-proyeccion"></a>

### 8.6.1. De world a cámara

En el modelo pinhole, un punto 3D se transforma primero al frame de cámara mediante una pose rígida y después se proyecta a píxeles mediante la matriz intrínseca. De forma simplificada:

```math
s\,p_{img}
=
K
\begin{bmatrix}R&t\end{bmatrix}
P_{world,h}.
```

Aquí $R$ y $t$ son una transformación entre frames; $K$ no es una pose, sino la matriz intrínseca de la cámara.

<a id="8-6-2-homografia-entre-planos"></a>

### 8.6.2. Homografía entre planos

Cuando los puntos de la escena pertenecen a un plano, la relación entre dos vistas puede describirse mediante una homografía. Esto permite corrección de perspectiva, registro de imágenes y ciertos problemas de estimación de pose planar.

<a id="8-6-3-no-confundir-h-y-t"></a>

### 8.6.3. No confundir una homografía con una pose SE(3)

Ambas pueden ser matrices homogéneas, pero representan objetos diferentes:

- una pose rígida 3D pertenece a $SE(3)$ y conserva distancias del cuerpo rígido;
- una homografía 2D es una transformación proyectiva definida salvo escala y puede modelar perspectiva.

**Código del apartado:**

- [06_vision_computador.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Matrices%20de%20Transformaci%C3%B3n/08_familias_geometricas/06_vision_computador.py) — El programa utiliza un tablero plano para separar claramente dos operaciones. Primero transforma puntos 3D desde `world` al frame de cámara mediante una pose rígida $[R\mid t]$ y los proyecta a píxeles mediante una matriz intrínseca $K$. Después aprovecha que todos los puntos pertenecen a un mismo plano para construir una homografía 2D a partir de sus esquinas y rectificar la perspectiva. Si OpenCV está disponible utiliza `cv2.getPerspectiveTransform`; en caso contrario calcula la homografía mediante DLT.

![Resultado del apartado 8.6: pose, proyección y homografía en visión por computador](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Matrices%20de%20Transformaci%C3%B3n/assets/08_familias_geometricas/06_vision_computador.png)

> La imagen final presenta en paralelo la vista del tablero proyectada por la cámara y su versión rectificada mediante una homografía. El panel separa explícitamente la pose rígida $[R,t]\in SE(3)$, la matriz intrínseca $K$ y la homografía proyectiva 2D.

[06_vision_computador.webm](https://github.com/user-attachments/assets/61d9123b-0fa7-4620-b331-24895fafc10f)

> El vídeo comienza con una cámara casi frontal y después modifica su pose para generar una vista en perspectiva del tablero. A continuación se construye una homografía entre las cuatro esquinas proyectadas y un rectángulo objetivo, y la cuadrícula se rectifica progresivamente hasta recuperar una vista frontal. La animación termina destacando que una pose $SE(3)$ y una homografía no representan el mismo objeto geométrico.

---

<a id="8-6-4-ideas-importantes"></a>

### 8.6.4. Ideas importantes

- La visión por computador utiliza simultáneamente poses rígidas, proyecciones y homografías; distinguirlas evita interpretar una transformación de imagen como si fuera una pose 3D.
- Para dominar el subapartado conviene relacionar entre sí **De world a cámara**, **Homografía entre planos**, **No confundir una homografía con una pose SE(3)**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="8-6-5-errores-comunes"></a>

### 8.6.5. Errores comunes

- Aplicar la fórmula sin identificar primero qué representa cada matriz y cada vector.
- Cambiar de convención a mitad del cálculo sin hacerlo explícito.

<a id="8-6-6-mini-resumen"></a>

### 8.6.6. Mini resumen

La visión por computador utiliza simultáneamente poses rígidas, proyecciones y homografías; distinguirlas evita interpretar una transformación de imagen como si fuera una pose 3D.

<a id="8-6-7-conexiones-otros-apartados"></a>

### 8.6.7. Conexiones con otros apartados

- [8.5. Grados de libertad e invariantes geométricos](#8-5-grados-de-libertad-e-invariantes-geometricos) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.1. Por qué un robot necesita muchos frames](#9-1-por-que-un-robot-necesita-muchos-frames) — continúa la progresión conceptual a partir de este resultado.

<a id="8-6-8-relaciones-disciplinas"></a>

### 8.6.8. Posibles relaciones con otras disciplinas

- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — afinidades, homografías y poses rígidas aparecen en modelos geométricos distintos.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — los movimientos físicos de un mecanismo deben modelarse con transformaciones rígidas, no con deformaciones generales.

<a id="8-6-9-siguiente-lectura"></a>

### 8.6.9. Siguiente lectura recomendada

Continúa con [8.7. Mini resumen del apartado 8](#sec-8-mini-resumen).

<a id="sec-8-mini-resumen"></a>

## 8.7. Mini resumen del apartado 8

Las familias euclídea, de similitud, afín y proyectiva forman una jerarquía de modelos con distintos grados de libertad e invariantes. Elegir correctamente la familia evita imponer un modelo demasiado rígido o interpretar como pose una deformación que no lo es.

### 8.7.1. Ideas fundamentales

- [8.1. Transformación euclídea o rígida](#8-1-transformacion-euclidea-o-rigida) — Una transformación euclídea o rígida conserva distancias y ángulos y representa movimientos físicos formados únicamente por rotación y traslación.
- [8.2. Transformación de similitud](#8-2-transformacion-de-similitud) — Una similitud añade una escala global a un movimiento euclídeo: conserva ángulos y proporciones, pero no las distancias absolutas.
- [8.3. Transformación afín](#8-3-transformacion-afin) — Una transformación afín permite una parte lineal general más una traslación, conserva rectas y paralelismo y puede incluir escalado no uniforme y cizallamiento.
- [8.4. Transformación proyectiva y homografía](#8-4-transformacion-proyectiva-y-homografia) — Una transformación proyectiva u homografía actúa sobre coordenadas homogéneas, conserva incidencia pero no paralelismo ni distancias y se define salvo un factor de escala.
- [8.5. Grados de libertad e invariantes geométricos](#8-5-grados-de-libertad-e-invariantes-geometricos) — Los grados de libertad y los invariantes permiten elegir la familia geométrica mínima capaz de explicar los datos sin introducir parámetros innecesarios.
- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — La visión por computador utiliza simultáneamente poses rígidas, proyecciones y homografías; distinguirlas evita interpretar una transformación de imagen como si fuera una pose 3D.

### 8.7.2. Conexión con el siguiente apartado

El siguiente bloque comienza en [9.1. Por qué un robot necesita muchos frames](#9-1-por-que-un-robot-necesita-muchos-frames). El objetivo es reutilizar lo aprendido aquí, no empezar una teoría aislada.

[⬆️ Volver al índice general](#indice)

---

<a id="9-matrices-de-transformacion-en-robotica-y-ros-2-tf2"></a>

# 9. Matrices de transformación en robótica y ROS 2 TF2

Las matrices anteriores dejan de ser un ejercicio abstracto cuando un sistema robótico tiene cámaras, LiDAR, IMU, ruedas y mapas, cada uno trabajando en su propio sistema de referencia. ROS 2 TF2 mantiene un árbol temporal de frames y permite consultar la transformación necesaria entre ellos. En esta wiki las futuras demos de TF2 se realizarán en **C++ sobre ROS 2 Iron**.

> **Nota de versión:** ROS 2 Iron ha alcanzado fin de vida en la documentación oficial. Se utiliza aquí porque es la distribución elegida para este proyecto. Los conceptos de TF2 descritos son estructurales; al migrar de distribución habrá que revisar APIs y documentación vigente.

## Bibliografía y enlaces de interés

- [ROS 2 Iron — About tf2](https://docs.ros.org/en/iron/Concepts/Intermediate/About-Tf2.html) — concepto de buffer, frames, broadcasters y consultas de transformaciones.
- [ROS 2 Iron — Writing a static broadcaster (C++)](https://docs.ros.org/en/iron/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Static-Broadcaster-Cpp.html) — publicación de relaciones estáticas entre frames.
- [ROS 2 Iron — Writing a broadcaster (C++)](https://docs.ros.org/en/iron/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Broadcaster-Cpp.html) — publicación de transformaciones dinámicas.
- [ROS 2 Iron — Writing a listener (C++)](https://docs.ros.org/en/iron/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Cpp.html) — recepción y consulta de transformaciones.
- [ROS 2 Iron — tf2_ros C++ API](https://docs.ros.org/en/iron/p/tf2_ros/generated/index.html) — referencia de clases `Buffer`, `TransformListener`, broadcasters y utilidades.
- [ROS 2 Iron — tf2 Matrix3x3](https://docs.ros.org/en/iron/p/tf2/generated/classtf2_1_1Matrix3x3.html) — conversión y convenciones RPY en TF2.

## 🧠 Mapa del apartado 9

```mermaid
flowchart LR
    A["9. Robótica y TF2"] --> B["9.1. Necesidad de frames"]
    A --> C["9.2. Árbol TF"]
    A --> D["9.3. Estáticas"]
    A --> E["9.4. Dinámicas"]
    A --> F["9.5. Listener y lookup"]
    A --> G["9.6. T ↔ TransformStamped"]
    A --> H["9.7. Cadena completa"]
    A --> I["9.8. Errores y depuración"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-1-por-que-un-robot-necesita-muchos-frames" "Ir a 9.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-2-arbol-de-transformaciones-de-tf2" "Ir a 9.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-3-transformaciones-estaticas" "Ir a 9.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-4-transformaciones-dinamicas-y-broadcaster" "Ir a 9.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-5-listener-buffer-y-lookup-de-transformaciones" "Ir a 9.5"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion" "Ir a 9.6"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-7-ejemplo-world-base-link-camera-link-objeto" "Ir a 9.7"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#9-8-errores-frecuentes-y-depuracion-de-tf2" "Ir a 9.8"
```

<a id="9-1-por-que-un-robot-necesita-muchos-frames"></a>

## 9.1. Por qué un robot necesita muchos frames

Un robot necesita múltiples frames porque cada sensor, cuerpo y mapa genera datos en un sistema local; la solución escalable es publicar relaciones entre esos frames.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.1. Por qué un robot necesita muchos frames"]
    A --> N1["9.1.1. Los datos nacen en sistemas locales"]
    A --> N2["9.1.2. Es mejor publicar relaciones locales"]
    A --> N3["9.1.3. Ejemplo de una detección"]
```


<a id="9-1-1-datos-nacen-en-frames-locales"></a>

### 9.1.1. Los datos nacen en sistemas locales

Una cámara entrega observaciones en su sistema óptico, un LiDAR mide respecto a su centro, la odometría estima el movimiento de la base y un mapa define una referencia global. Pretender que todos los sensores produzcan directamente coordenadas globales duplicaría transformaciones y acoplaría demasiado los nodos.

<a id="9-1-2-relaciones-locales"></a>

### 9.1.2. Es mejor publicar relaciones locales

Cada componente puede conocer solo su relación natural:

```text
base_link → camera_link
base_link → lidar_link
odom → base_link
map → odom
```

TF2 compone estas relaciones cuando otro nodo pregunta por una transformación lejana.

<a id="9-1-3-ejemplo-deteccion"></a>

### 9.1.3. Ejemplo de una detección

Si una cámara detecta un objeto en ${}^{camera}p$, un nodo de navegación puede necesitar ${}^{map}p$. No debería recalcular manualmente cada montaje del robot: consulta la transformación entre `camera_link` y `map` en TF2 y transforma la medida.

> 🖼️ **Imagen pendiente:** insertar una arquitectura de robot con sensores y flechas de frames locales hacia un árbol TF.

<a id="9-1-4-ideas-importantes"></a>

### 9.1.4. Ideas importantes

- Un robot necesita múltiples frames porque cada sensor, cuerpo y mapa genera datos en un sistema local; la solución escalable es publicar relaciones entre esos frames.
- Para dominar el subapartado conviene relacionar entre sí **Los datos nacen en sistemas locales**, **Es mejor publicar relaciones locales**, **Ejemplo de una detección**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-1-5-errores-comunes"></a>

### 9.1.5. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="9-1-6-mini-resumen"></a>

### 9.1.6. Mini resumen

Un robot necesita múltiples frames porque cada sensor, cuerpo y mapa genera datos en un sistema local; la solución escalable es publicar relaciones entre esos frames.

<a id="9-1-7-conexiones-otros-apartados"></a>

### 9.1.7. Conexiones con otros apartados

- [8.6. Relación con visión por computador](#8-6-relacion-con-vision-por-computador) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.2. Árbol de transformaciones de TF2](#9-2-arbol-de-transformaciones-de-tf2) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-1-8-relaciones-disciplinas"></a>

### 9.1.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-1-9-siguiente-lectura"></a>

### 9.1.9. Siguiente lectura recomendada

Continúa con [9.2. Árbol de transformaciones de TF2](#9-2-arbol-de-transformaciones-de-tf2).

<a id="9-2-arbol-de-transformaciones-de-tf2"></a>

## 9.2. Árbol de transformaciones de TF2

TF2 organiza las relaciones entre frames en un árbol temporal que permite consultar transformaciones indirectas componiendo automáticamente los enlaces disponibles.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.2. Árbol de transformaciones de TF2"]
    A --> N1["9.2.1. Estructura de árbol"]
    A --> N2["9.2.2. Qué publica una relación parent-child"]
    A --> N3["9.2.3. El tiempo forma parte del problema"]
```


<a id="9-2-1-estructura-arbol"></a>

### 9.2.1. Estructura de árbol

TF2 organiza relaciones parent-child entre frames. Un frame hijo debe tener un único padre dentro del árbol para una instancia temporal coherente. Las transformaciones pueden ser estáticas o variar con el tiempo.

Ejemplo:

```text
map
└── odom
    └── base_link
        ├── camera_link
        │   └── camera_optical_frame
        └── lidar_link
```

<a id="9-2-2-transformacion-parent-child"></a>

### 9.2.2. Qué publica una relación parent-child

Un `TransformStamped` contiene, entre otros datos:

- `header.frame_id`: frame padre;
- `child_frame_id`: frame hijo;
- traslación del hijo respecto al padre;
- orientación del hijo respecto al padre;
- timestamp.

Geométricamente puede interpretarse como ${}^{parent}T_{child}$.

<a id="9-2-3-tiempo"></a>

### 9.2.3. El tiempo forma parte del problema

Las transformaciones dinámicas no son una única matriz para siempre. Conceptualmente tenemos:

```math
{}^{A}T_{B}(t).
```

Consultar una transformación en el instante equivocado puede producir errores aunque las matrices y frames sean correctos.

> 🖼️ **Imagen pendiente:** insertar un árbol TF con enlaces estáticos diferenciados de enlaces dinámicos y timestamps asociados.

<a id="9-2-4-ideas-importantes"></a>

### 9.2.4. Ideas importantes

- TF2 organiza las relaciones entre frames en un árbol temporal que permite consultar transformaciones indirectas componiendo automáticamente los enlaces disponibles.
- Para dominar el subapartado conviene relacionar entre sí **Estructura de árbol**, **Qué publica una relación parent-child**, **El tiempo forma parte del problema**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-2-5-errores-comunes"></a>

### 9.2.5. Errores comunes

- Intercambiar source y target o publicar una relación parent-child en la dirección contraria.
- Ignorar la marca temporal o consultar una transformación fuera del intervalo disponible en el buffer.

<a id="9-2-6-mini-resumen"></a>

### 9.2.6. Mini resumen

TF2 organiza las relaciones entre frames en un árbol temporal que permite consultar transformaciones indirectas componiendo automáticamente los enlaces disponibles.

<a id="9-2-7-conexiones-otros-apartados"></a>

### 9.2.7. Conexiones con otros apartados

- [9.1. Por qué un robot necesita muchos frames](#9-1-por-que-un-robot-necesita-muchos-frames) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.3. Transformaciones estáticas](#9-3-transformaciones-estaticas) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-2-8-relaciones-disciplinas"></a>

### 9.2.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-2-9-siguiente-lectura"></a>

### 9.2.9. Siguiente lectura recomendada

Continúa con [9.3. Transformaciones estáticas](#9-3-transformaciones-estaticas).

<a id="9-3-transformaciones-estaticas"></a>

## 9.3. Transformaciones estáticas

Una transformación estática modela una relación rígida que no cambia con el tiempo, como el montaje fijo de una cámara respecto al chasis del robot.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.3. Transformaciones estáticas"]
    A --> N1["9.3.1. Cuándo una transformación es estática"]
    A --> N2["9.3.2. Correspondencia con la matriz homogénea"]
    A --> N3["9.3.3. Demo prevista en ROS 2 Iron"]
```


<a id="9-3-1-cuando-son-estaticas"></a>

### 9.3.1. Cuándo una transformación es estática

Una relación es estática si los frames no se mueven entre sí. Ejemplos:

- `base_link → camera_link` para una cámara rígidamente atornillada;
- `base_link → lidar_link`;
- `camera_link → camera_optical_frame` si la convención óptica es fija.

<a id="9-3-2-matriz-a-transformstamped"></a>

### 9.3.2. Correspondencia con la matriz homogénea

Si tenemos:

```math
{}^{base}T_{camera}
=
\begin{bmatrix}
R&t\\0&1
\end{bmatrix},
```

los tres valores de $t$ se publican como traslación y $R$ se convierte normalmente a cuaternión para rellenar `transform.rotation`.

<a id="9-3-3-demo-cpp"></a>

### 9.3.3. Demo prevista en ROS 2 Iron

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** crear un nodo con `tf2_ros::StaticTransformBroadcaster` que publique `base_link → camera_link` a partir de una traslación y una orientación conocidas. Mostrar también cómo comprobarla con `tf2_echo`.

> 🖼️ **Imagen pendiente:** insertar una captura de RViz mostrando `base_link` y `camera_link` con la relación estática.

> 🎥 **Vídeo pendiente:** insertar una demostración donde el robot se mueve en RViz y se vea que `camera_link` mantiene exactamente la misma pose relativa a `base_link`.

<a id="9-3-4-ideas-importantes"></a>

### 9.3.4. Ideas importantes

- Una transformación estática modela una relación rígida que no cambia con el tiempo, como el montaje fijo de una cámara respecto al chasis del robot.
- Para dominar el subapartado conviene relacionar entre sí **Cuándo una transformación es estática**, **Correspondencia con la matriz homogénea**, **Demo prevista en ROS 2 Iron**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-3-5-errores-comunes"></a>

### 9.3.5. Errores comunes

- Aplicar la fórmula sin identificar primero qué representa cada matriz y cada vector.
- Cambiar de convención a mitad del cálculo sin hacerlo explícito.

<a id="9-3-6-mini-resumen"></a>

### 9.3.6. Mini resumen

Una transformación estática modela una relación rígida que no cambia con el tiempo, como el montaje fijo de una cámara respecto al chasis del robot.

<a id="9-3-7-conexiones-otros-apartados"></a>

### 9.3.7. Conexiones con otros apartados

- [9.2. Árbol de transformaciones de TF2](#9-2-arbol-de-transformaciones-de-tf2) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.4. Transformaciones dinámicas y broadcaster](#9-4-transformaciones-dinamicas-y-broadcaster) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-3-8-relaciones-disciplinas"></a>

### 9.3.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-3-9-siguiente-lectura"></a>

### 9.3.9. Siguiente lectura recomendada

Continúa con [9.4. Transformaciones dinámicas y broadcaster](#9-4-transformaciones-dinamicas-y-broadcaster).

<a id="9-4-transformaciones-dinamicas-y-broadcaster"></a>

## 9.4. Transformaciones dinámicas y broadcaster

Una transformación dinámica incorpora el tiempo y debe publicarse de forma continua cuando la pose relativa entre dos frames evoluciona durante la ejecución.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.4. Transformaciones dinámicas y broadcaster"]
    A --> N1["9.4.1. Transformación en función del tiempo"]
    A --> N2["9.4.2. TransformBroadcaster"]
    A --> N3["9.4.3. Demo prevista"]
```


<a id="9-4-1-transformacion-en-funcion-tiempo"></a>

### 9.4.1. Transformación en función del tiempo

Si un robot móvil avanza, ${}^{odom}T_{base}(t)$ cambia. Un broadcaster dinámico publica nuevas muestras con timestamps para que TF2 pueda mantener un historial limitado y responder consultas temporales.

<a id="9-4-2-transformbroadcaster"></a>

### 9.4.2. TransformBroadcaster

En C++ se utilizará `tf2_ros::TransformBroadcaster`. El nodo construirá un `geometry_msgs::msg::TransformStamped`, rellenará la traslación y orientación y lo enviará con `sendTransform()`.

La demo debe conectar explícitamente los campos del mensaje con la matriz matemática que representan.

<a id="9-4-3-demo"></a>

### 9.4.3. Demo prevista

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** crear un nodo que haga mover `base_link` respecto a `world` siguiendo una trayectoria circular o sinusoidal. Calcular la pose matemática y publicar la misma transformación mediante TF2.

> 🖼️ **Imagen pendiente:** insertar RViz con la trayectoria y los frames `world` y `base_link`.

> 🎥 **Vídeo pendiente:** insertar la ejecución en RViz mostrando el frame dinámico y la salida simultánea de `tf2_echo`.

<a id="9-4-4-ideas-importantes"></a>

### 9.4.4. Ideas importantes

- Una transformación dinámica incorpora el tiempo y debe publicarse de forma continua cuando la pose relativa entre dos frames evoluciona durante la ejecución.
- Para dominar el subapartado conviene relacionar entre sí **Transformación en función del tiempo**, **TransformBroadcaster**, **Demo prevista**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-4-5-errores-comunes"></a>

### 9.4.5. Errores comunes

- Intercambiar source y target o publicar una relación parent-child en la dirección contraria.
- Ignorar la marca temporal o consultar una transformación fuera del intervalo disponible en el buffer.

<a id="9-4-6-mini-resumen"></a>

### 9.4.6. Mini resumen

Una transformación dinámica incorpora el tiempo y debe publicarse de forma continua cuando la pose relativa entre dos frames evoluciona durante la ejecución.

<a id="9-4-7-conexiones-otros-apartados"></a>

### 9.4.7. Conexiones con otros apartados

- [9.3. Transformaciones estáticas](#9-3-transformaciones-estaticas) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.5. Listener, buffer y lookup de transformaciones](#9-5-listener-buffer-y-lookup-de-transformaciones) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-4-8-relaciones-disciplinas"></a>

### 9.4.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-4-9-siguiente-lectura"></a>

### 9.4.9. Siguiente lectura recomendada

Continúa con [9.5. Listener, buffer y lookup de transformaciones](#9-5-listener-buffer-y-lookup-de-transformaciones).

<a id="9-5-listener-buffer-y-lookup-de-transformaciones"></a>

## 9.5. Listener, buffer y lookup de transformaciones

El listener y el buffer de TF2 almacenan el historial de transformaciones y permiten resolver consultas target/source en el instante apropiado.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.5. Listener, buffer y lookup de transformaciones"]
    A --> N1["9.5.1. Buffer de transformaciones"]
    A --> N2["9.5.2. Consulta target/source"]
    A --> N3["9.5.3. Demo prevista"]
```


<a id="9-5-1-buffer"></a>

### 9.5.1. Buffer de transformaciones

Un `tf2_ros::Buffer` almacena las transformaciones recibidas. Un `TransformListener` alimenta ese buffer a partir de los mensajes TF publicados por el sistema.

<a id="9-5-2-lookup-transform"></a>

### 9.5.2. Consulta target/source

Conceptualmente, una llamada para obtener la transformación desde `source` hacia `target` debe responder a la pregunta:

> “¿Qué transformación necesito para expresar datos que están en `source` dentro de `target`?”

La notación equivalente es:

```math
{}^{target}T_{source}.
```

Esta relación ayuda a recordar el orden de los argumentos sin depender de memorización mecánica.

<a id="9-5-3-demo-listener"></a>

### 9.5.3. Demo prevista

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** crear un listener que consulte ${}^{world}T_{camera}$ aunque ningún nodo la publique directamente; TF2 deberá obtenerla componiendo `world → base_link → camera_link`.

> 🎥 **Vídeo pendiente:** mostrar en terminal la transformación compuesta mientras se mueve `base_link`.

<a id="9-5-4-ideas-importantes"></a>

### 9.5.4. Ideas importantes

- El listener y el buffer de TF2 almacenan el historial de transformaciones y permiten resolver consultas target/source en el instante apropiado.
- Para dominar el subapartado conviene relacionar entre sí **Buffer de transformaciones**, **Consulta target/source**, **Demo prevista**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-5-5-errores-comunes"></a>

### 9.5.5. Errores comunes

- Intercambiar source y target o publicar una relación parent-child en la dirección contraria.
- Ignorar la marca temporal o consultar una transformación fuera del intervalo disponible en el buffer.

<a id="9-5-6-mini-resumen"></a>

### 9.5.6. Mini resumen

El listener y el buffer de TF2 almacenan el historial de transformaciones y permiten resolver consultas target/source en el instante apropiado.

<a id="9-5-7-conexiones-otros-apartados"></a>

### 9.5.7. Conexiones con otros apartados

- [9.4. Transformaciones dinámicas y broadcaster](#9-4-transformaciones-dinamicas-y-broadcaster) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-5-8-relaciones-disciplinas"></a>

### 9.5.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-5-9-siguiente-lectura"></a>

### 9.5.9. Siguiente lectura recomendada

Continúa con [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion).

<a id="9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion"></a>

## 9.6. De matriz homogénea a TransformStamped y cuaternión

La conversión entre una matriz homogénea y TransformStamped exige separar traslación y orientación, convirtiendo la matriz R a un cuaternión coherente y normalizado.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.6. De matriz homogénea a TransformStamped y cuaternión"]
    A --> N1["9.6.1. Extraer la traslación"]
    A --> N2["9.6.2. Convertir R a cuaternión"]
    A --> N3["9.6.3. RPY en TF2"]
```


<a id="9-6-1-extraer-t"></a>

### 9.6.1. Extraer la traslación

De:

```math
T=
\begin{bmatrix}
R & t\\0&1
\end{bmatrix}
```

se extrae directamente:

```math
t=
\begin{bmatrix}
T_{14}\\T_{24}\\T_{34}
\end{bmatrix}.
```

Estos valores corresponden a `translation.x`, `translation.y` y `translation.z`.

<a id="9-6-2-convertir-r-cuaternion"></a>

### 9.6.2. Convertir R a cuaternión

ROS transmite orientaciones en `geometry_msgs` mediante cuaterniones. Por tanto, el bloque $R$ se convierte a un cuaternión unitario. TF2 proporciona clases como `tf2::Matrix3x3` y `tf2::Quaternion` para estas conversiones.

Es esencial normalizar el cuaternión y respetar el orden `x, y, z, w` utilizado por el mensaje.

<a id="9-6-3-rpy-en-tf2"></a>

### 9.6.3. RPY en TF2

La documentación de `tf2::Matrix3x3::setRPY` define roll, pitch y yaw respecto a ejes XYZ fijos. Esta convención debe mantenerse consistente con la usada para generar la matriz matemática.

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** crear una utilidad que reciba una matriz de rotación y traslación, genere un `TransformStamped`, convierta $R$ a cuaternión y vuelva a reconstruir $R$ para comprobar consistencia.

<a id="9-6-4-ideas-importantes"></a>

### 9.6.4. Ideas importantes

- La conversión entre una matriz homogénea y TransformStamped exige separar traslación y orientación, convirtiendo la matriz R a un cuaternión coherente y normalizado.
- Para dominar el subapartado conviene relacionar entre sí **Extraer la traslación**, **Convertir R a cuaternión**, **RPY en TF2**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-6-5-errores-comunes"></a>

### 9.6.5. Errores comunes

- Olvidar el papel de la coordenada w al distinguir puntos y direcciones.
- Normalizar automáticamente un vector homogéneo sin comprobar si w es cero o si se trata de una dirección.

<a id="9-6-6-mini-resumen"></a>

### 9.6.6. Mini resumen

La conversión entre una matriz homogénea y TransformStamped exige separar traslación y orientación, convirtiendo la matriz R a un cuaternión coherente y normalizado.

<a id="9-6-7-conexiones-otros-apartados"></a>

### 9.6.7. Conexiones con otros apartados

- [9.5. Listener, buffer y lookup de transformaciones](#9-5-listener-buffer-y-lookup-de-transformaciones) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-6-8-relaciones-disciplinas"></a>

### 9.6.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-6-9-siguiente-lectura"></a>

### 9.6.9. Siguiente lectura recomendada

Continúa con [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto).

<a id="9-7-ejemplo-world-base-link-camera-link-objeto"></a>

## 9.7. Ejemplo world → base_link → camera_link → objeto

La cadena world → base_link → camera_link → objeto muestra cómo la teoría de composición de matrices se traduce directamente en una consulta práctica de TF2.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.7. Ejemplo world → base_link → camera_link → objeto"]
    A --> N1["9.7.1. Planteamiento"]
    A --> N2["9.7.2. Solución matemática"]
    A --> N3["9.7.3. Solución con TF2"]
```


<a id="9-7-1-planteamiento"></a>

### 9.7.1. Planteamiento

Queremos representar un objeto detectado por una cámara en coordenadas globales. Conocemos:

```math
{}^{world}T_{base},
\quad
{}^{base}T_{camera},
\quad
{}^{camera}p_{obj}.
```

<a id="9-7-2-solucion-matematica"></a>

### 9.7.2. Solución matemática

```math
{}^{world}p_{obj}
=
{}^{world}T_{base}
{}^{base}T_{camera}
{}^{camera}p_{obj}.
```

Si además conocemos una orientación completa del objeto en cámara, podemos utilizar ${}^{camera}T_{obj}$ y obtener:

```math
{}^{world}T_{obj}
=
{}^{world}T_{base}
{}^{base}T_{camera}
{}^{camera}T_{obj}.
```

<a id="9-7-3-solucion-tf2"></a>

### 9.7.3. Solución con TF2

En ROS 2 no es necesario multiplicar manualmente toda la cadena si TF2 conoce los frames. El nodo puede consultar la transformación apropiada y aplicar la conversión al dato.

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** construir una demo completa con un broadcaster dinámico `world → base_link`, uno estático `base_link → camera_link`, un frame/objeto detectado respecto a cámara y un listener que obtenga la pose global del objeto.

> 🖼️ **Imagen pendiente:** insertar RViz con los cuatro frames y el objeto.

> 🎥 **Vídeo pendiente:** insertar la demo completa moviendo el robot mientras el objeto conserva o cambia su pose según el escenario elegido.

<a id="9-7-4-ideas-importantes"></a>

### 9.7.4. Ideas importantes

- La cadena world → base_link → camera_link → objeto muestra cómo la teoría de composición de matrices se traduce directamente en una consulta práctica de TF2.
- Para dominar el subapartado conviene relacionar entre sí **Planteamiento**, **Solución matemática**, **Solución con TF2**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-7-5-errores-comunes"></a>

### 9.7.5. Errores comunes

- Intercambiar source y target o publicar una relación parent-child en la dirección contraria.
- Ignorar la marca temporal o consultar una transformación fuera del intervalo disponible en el buffer.

<a id="9-7-6-mini-resumen"></a>

### 9.7.6. Mini resumen

La cadena world → base_link → camera_link → objeto muestra cómo la teoría de composición de matrices se traduce directamente en una consulta práctica de TF2.

<a id="9-7-7-conexiones-otros-apartados"></a>

### 9.7.7. Conexiones con otros apartados

- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — aporta el contexto inmediatamente anterior para entender este concepto.
- [9.8. Errores frecuentes y depuración de TF2](#9-8-errores-frecuentes-y-depuracion-de-tf2) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-7-8-relaciones-disciplinas"></a>

### 9.7.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-7-9-siguiente-lectura"></a>

### 9.7.9. Siguiente lectura recomendada

Continúa con [9.8. Errores frecuentes y depuración de TF2](#9-8-errores-frecuentes-y-depuracion-de-tf2).

<a id="9-8-errores-frecuentes-y-depuracion-de-tf2"></a>

## 9.8. Errores frecuentes y depuración de TF2

Depurar TF2 exige comprobar simultáneamente topología del árbol, dirección source/target, marcas de tiempo, nombres de frames y coherencia de las convenciones geométricas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["9.8. Errores frecuentes y depuración de TF2"]
    A --> N1["9.8.1. Errores conceptuales"]
    A --> N2["9.8.2. Herramientas de depuración"]
    A --> N3["9.8.3. Método recomendado"]
```


<a id="9-8-1-errores-conceptuales"></a>

### 9.8.1. Errores conceptuales

| Error | Causa habitual | Comprobación |
|---|---|---|
| Transformación “al revés” | Confundir target/source o parent/child | Escribir ${}^{target}T_{source}$ antes del código |
| Cámara desplazada correctamente pero orientada mal | Convención RPY/cuaternión incorrecta | Visualizar ejes en RViz y comprobar $R$ |
| Saltos o extrapolation errors | Timestamp incorrecto | Revisar tiempos y disponibilidad en buffer |
| Frame inexistente | Nombre inconsistente | Inspeccionar árbol TF |
| Cuaternión inválido | No normalizado | Comprobar norma cercana a 1 |

<a id="9-8-2-herramientas"></a>

### 9.8.2. Herramientas de depuración

Son especialmente útiles:

- `tf2_echo` para consultar una relación;
- RViz para visualizar frames;
- herramientas de generación/inspección del árbol TF;
- `ros2 topic echo /tf` y `/tf_static` cuando sea necesario inspeccionar mensajes.

<a id="9-8-3-metodo-de-depuracion"></a>

### 9.8.3. Método recomendado

1. Verificar primero una transformación local simple.
2. Comprobar traslación sin rotación.
3. Comprobar orientación con ejes visibles.
4. Confirmar parent y child.
5. Añadir composición con el siguiente frame.
6. Solo después depurar la cadena completa.

> 🧪 **Código pendiente (C++ / ROS 2 Iron):** crear una demo deliberadamente configurable para introducir errores de signo, inversión, cuaternión no normalizado y timestamp, y documentar cómo detectarlos.

---

<a id="9-8-4-ideas-importantes"></a>

### 9.8.4. Ideas importantes

- Depurar TF2 exige comprobar simultáneamente topología del árbol, dirección source/target, marcas de tiempo, nombres de frames y coherencia de las convenciones geométricas.
- Para dominar el subapartado conviene relacionar entre sí **Errores conceptuales**, **Herramientas de depuración**, **Método recomendado**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="9-8-5-mini-resumen"></a>

### 9.8.5. Mini resumen

Depurar TF2 exige comprobar simultáneamente topología del árbol, dirección source/target, marcas de tiempo, nombres de frames y coherencia de las convenciones geométricas.

<a id="9-8-6-conexiones-otros-apartados"></a>

### 9.8.6. Conexiones con otros apartados

- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — aporta el contexto inmediatamente anterior para entender este concepto.
- [10.1. Tabla resumen de matrices y representaciones](#10-1-tabla-resumen-de-matrices-y-representaciones) — continúa la progresión conceptual a partir de este resultado.
- [6.5. Cadenas world → robot → sensor → objeto](#6-5-cadenas-world-robot-sensor-objeto) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="9-8-7-relaciones-disciplinas"></a>

### 9.8.7. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — broadcasters, listeners y buffers de TF2 forman parte de la infraestructura de un robot.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — cámaras y objetos detectados necesitan transformar posiciones entre camera, base y world.

<a id="9-8-8-siguiente-lectura"></a>

### 9.8.8. Siguiente lectura recomendada

Continúa con [9.9. Mini resumen del apartado 9](#sec-9-mini-resumen).

<a id="sec-9-mini-resumen"></a>

## 9.9. Mini resumen del apartado 9

TF2 convierte la teoría de frames en infraestructura de software: publica relaciones estáticas o dinámicas, mantiene un buffer temporal y resuelve consultas entre sistemas. La misma notación de composición e inversión de matrices permite anticipar y depurar el comportamiento de ROS 2.

### 9.9.1. Ideas fundamentales

- [9.1. Por qué un robot necesita muchos frames](#9-1-por-que-un-robot-necesita-muchos-frames) — Un robot necesita múltiples frames porque cada sensor, cuerpo y mapa genera datos en un sistema local; la solución escalable es publicar relaciones entre esos frames.
- [9.2. Árbol de transformaciones de TF2](#9-2-arbol-de-transformaciones-de-tf2) — TF2 organiza las relaciones entre frames en un árbol temporal que permite consultar transformaciones indirectas componiendo automáticamente los enlaces disponibles.
- [9.3. Transformaciones estáticas](#9-3-transformaciones-estaticas) — Una transformación estática modela una relación rígida que no cambia con el tiempo, como el montaje fijo de una cámara respecto al chasis del robot.
- [9.4. Transformaciones dinámicas y broadcaster](#9-4-transformaciones-dinamicas-y-broadcaster) — Una transformación dinámica incorpora el tiempo y debe publicarse de forma continua cuando la pose relativa entre dos frames evoluciona durante la ejecución.
- [9.5. Listener, buffer y lookup de transformaciones](#9-5-listener-buffer-y-lookup-de-transformaciones) — El listener y el buffer de TF2 almacenan el historial de transformaciones y permiten resolver consultas target/source en el instante apropiado.
- [9.6. De matriz homogénea a TransformStamped y cuaternión](#9-6-de-matriz-homogenea-a-transformstamped-y-cuaternion) — La conversión entre una matriz homogénea y TransformStamped exige separar traslación y orientación, convirtiendo la matriz R a un cuaternión coherente y normalizado.
- [9.7. Ejemplo world → base_link → camera_link → objeto](#9-7-ejemplo-world-base-link-camera-link-objeto) — La cadena world → base_link → camera_link → objeto muestra cómo la teoría de composición de matrices se traduce directamente en una consulta práctica de TF2.
- [9.8. Errores frecuentes y depuración de TF2](#9-8-errores-frecuentes-y-depuracion-de-tf2) — Depurar TF2 exige comprobar simultáneamente topología del árbol, dirección source/target, marcas de tiempo, nombres de frames y coherencia de las convenciones geométricas.

### 9.9.2. Conexión con el siguiente apartado

El cierre natural de la parte aplicada conduce a [10.1. Tabla resumen de matrices y representaciones](#10-1-tabla-resumen-de-matrices-y-representaciones), donde se comparan de forma compacta las representaciones estudiadas.

[⬆️ Volver al índice general](#indice)

---

<a id="10-resumen-errores-y-conexiones"></a>

# 10. Resumen, errores y conexiones

> **Función de este apartado:** los errores y conexiones de las secciones anteriores ya se han situado junto al concepto al que pertenecen. Este apartado se conserva como **síntesis global y procedimiento de consulta**, no como sustituto de esos cierres locales.

El objetivo final no es memorizar decenas de matrices, sino adquirir un método para razonar con ellas. Si se identifican correctamente los frames, la dirección de la transformación, la convención de orientación y la familia geométrica, las ecuaciones suelen quedar determinadas casi por completo.

## Bibliografía y enlaces de interés

- [Modern Robotics — Chapter 3 resources](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) — material de referencia sobre movimientos rígidos, rotaciones y transformaciones homogéneas.
- [Joan Solà et al. — A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) — resumen práctico de $SO(3)$, $SE(3)$ y operaciones locales.
- [ROS 2 Iron — About tf2](https://docs.ros.org/en/iron/Concepts/Intermediate/About-Tf2.html) — aplicación de relaciones entre frames en ROS 2.
- [OpenCV — Basic concepts of the homography](https://docs.opencv.org/4.11.0/d9/dab/tutorial_homography.html) — conexión con geometría proyectiva y visión.

## 🧠 Mapa del apartado 10

```mermaid
flowchart LR
    A["10. Resumen"] --> B["10.1. Tabla resumen"]
    A --> C["10.2. Errores conceptuales"]
    A --> D["10.3. Procedimiento"]
    A --> E["10.4. Conexiones"]
    A --> F["10.5. Resumen final"]

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-1-tabla-resumen-de-matrices-y-representaciones" "Ir a 10.1"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-2-errores-conceptuales-frecuentes" "Ir a 10.2"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-3-procedimiento-recomendado-para-resolver-problemas-de-frames" "Ir a 10.3"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-4-conexiones-con-otras-materias-de-robotica" "Ir a 10.4"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformaci%C3%B3n#10-5-resumen-final" "Ir a 10.5"
```

<a id="10-1-tabla-resumen-de-matrices-y-representaciones"></a>

## 10.1. Tabla resumen de matrices y representaciones

Las tablas comparativas condensan qué estructura, grados de libertad y propiedades caracterizan a las principales matrices y representaciones estudiadas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["10.1. Tabla resumen de matrices y representaciones"]
    A --> N1["10.1.1. Transformaciones básicas"]
    A --> N2["10.1.2. Representaciones de orientación"]
    A --> N3["10.1.3. Representaciones de pose"]
```


<a id="10-1-1-transformaciones-basicas"></a>

### 10.1.1. Transformaciones básicas

| Concepto | Forma típica | Observación |
|---|---|---|
| Rotación 2D | $R\in SO(2)$ | Conserva origen, distancia y ángulos |
| Rotación 3D | $R\in SO(3)$ | $R^{-1}=R^T$, $\det R=1$ |
| Traslación | $p'=p+t$ | No es lineal en coordenadas cartesianas originales |
| Afín | $p'=Ap+t$ | Combina transformación lineal y traslación |
| Rígida 3D | $T=[R\ t; 0\ 1]\in SE(3)$ | Representa pose de cuerpo rígido |
| Homografía 2D | $p'\sim Hp$ | Proyectiva, definida salvo escala |

<a id="10-1-2-representaciones-orientacion"></a>

### 10.1.2. Representaciones de orientación

| Representación | Dimensión almacenada | Uso típico |
|---|---:|---|
| Matriz de rotación | 9 | Composición y transformación de vectores |
| RPY / Euler | 3 | Interfaz humana y configuraciones |
| Eje-ángulo | eje + ángulo | Interpretación geométrica |
| Vector de Rodrigues | 3 | Visión y optimización |
| Cuaternión | 4 | ROS, interpolación y orientación sin gimbal lock |
| $so(3)$ | 3 local | Incrementos y errores |

<a id="10-1-3-representaciones-pose"></a>

### 10.1.3. Representaciones de pose

Para una pose rígida 3D podemos usar:

- par $(R,t)$;
- matriz homogénea $T\in SE(3)$;
- traslación + cuaternión;
- coordenadas locales $\xi\in se(3)$ para incrementos o errores.

No son objetos independientes: son distintas formas de codificar o parametrizar la misma geometría, con matices sobre singularidades y dominios.

<a id="10-1-4-ideas-importantes"></a>

### 10.1.4. Ideas importantes

- Las tablas comparativas condensan qué estructura, grados de libertad y propiedades caracterizan a las principales matrices y representaciones estudiadas.
- Para dominar el subapartado conviene relacionar entre sí **Transformaciones básicas**, **Representaciones de orientación**, **Representaciones de pose**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="10-1-5-errores-comunes"></a>

### 10.1.5. Errores comunes

- Aplicar la fórmula sin identificar primero qué representa cada matriz y cada vector.
- Cambiar de convención a mitad del cálculo sin hacerlo explícito.

<a id="10-1-6-mini-resumen"></a>

### 10.1.6. Mini resumen

Las tablas comparativas condensan qué estructura, grados de libertad y propiedades caracterizan a las principales matrices y representaciones estudiadas.

<a id="10-1-7-conexiones-otros-apartados"></a>

### 10.1.7. Conexiones con otros apartados

- [9.8. Errores frecuentes y depuración de TF2](#9-8-errores-frecuentes-y-depuracion-de-tf2) — aporta el contexto inmediatamente anterior para entender este concepto.
- [10.2. Errores conceptuales frecuentes](#10-2-errores-conceptuales-frecuentes) — continúa la progresión conceptual a partir de este resultado.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="10-1-8-relaciones-disciplinas"></a>

### 10.1.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki), [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki), [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) y [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) reutilizan directamente el lenguaje de frames, poses y transformaciones.

<a id="10-1-9-siguiente-lectura"></a>

### 10.1.9. Siguiente lectura recomendada

Continúa con [10.2. Errores conceptuales frecuentes](#10-2-errores-conceptuales-frecuentes).

<a id="10-2-errores-conceptuales-frecuentes"></a>

## 10.2. Errores conceptuales frecuentes

Los errores más peligrosos no suelen ser aritméticos, sino conceptuales: confundir coordenadas con objetos, invertir transformaciones, mezclar convenciones o aceptar matrices de rotación inválidas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["10.2. Errores conceptuales frecuentes"]
    A --> N1["10.2.1. Confundir el punto con sus coordenadas"]
    A --> N2["10.2.2. Invertir la dirección de una transformación"]
    A --> N3["10.2.3. Mezclar convenciones de rotación"]
    A --> N4["10.2.4. Tratar una rotación como una matriz cualquiera"]
```


<a id="10-2-1-confundir-punto-frame"></a>

### 10.2.1. Confundir el punto con sus coordenadas

Un punto físico no “cambia” porque sus coordenadas sean distintas en dos frames. Las coordenadas son dependientes del sistema de referencia.

<a id="10-2-2-confundir-direccion-transformacion"></a>

### 10.2.2. Invertir la dirección de una transformación

Si ${}^{A}T_{B}$ transforma B → A, no puede utilizarse directamente para transformar A → B. Para ello hace falta:

```math
{}^{B}T_{A}=({}^{A}T_{B})^{-1}.
```

<a id="10-2-3-mezclar-convenciones"></a>

### 10.2.3. Mezclar convenciones de rotación

Errores típicos:

- usar una matriz activa y explicar el resultado como cambio pasivo;
- mezclar vectores fila con vectores columna;
- cambiar el orden Euler sin documentarlo;
- interpretar RPY intrínseco como extrínseco;
- confundir el orden del cuaternión.

<a id="10-2-4-tratar-r-como-matriz-general"></a>

### 10.2.4. Tratar una rotación como una matriz cualquiera

Una matriz de rotación debe permanecer en $SO(3)$. Si debido a ruido u optimización las columnas dejan de ser ortonormales, ya no representa exactamente una rotación. En aplicaciones reales puede ser necesario reortogonalizar o utilizar parametrizaciones que respeten la estructura del grupo.

> 🖼️ **Imagen pendiente:** insertar una tabla visual de “error → síntoma → solución” con ejemplos de frames invertidos y signos incorrectos.

<a id="10-2-5-ideas-importantes"></a>

### 10.2.5. Ideas importantes

- Los errores más peligrosos no suelen ser aritméticos, sino conceptuales: confundir coordenadas con objetos, invertir transformaciones, mezclar convenciones o aceptar matrices de rotación inválidas.
- Para dominar el subapartado conviene relacionar entre sí **Confundir el punto con sus coordenadas**, **Invertir la dirección de una transformación**, **Mezclar convenciones de rotación**, **Tratar una rotación como una matriz cualquiera**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="10-2-6-mini-resumen"></a>

### 10.2.6. Mini resumen

Los errores más peligrosos no suelen ser aritméticos, sino conceptuales: confundir coordenadas con objetos, invertir transformaciones, mezclar convenciones o aceptar matrices de rotación inválidas.

<a id="10-2-7-conexiones-otros-apartados"></a>

### 10.2.7. Conexiones con otros apartados

- [10.1. Tabla resumen de matrices y representaciones](#10-1-tabla-resumen-de-matrices-y-representaciones) — aporta el contexto inmediatamente anterior para entender este concepto.
- [10.3. Procedimiento recomendado para resolver problemas de frames](#10-3-procedimiento-recomendado-para-resolver-problemas-de-frames) — continúa la progresión conceptual a partir de este resultado.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="10-2-8-relaciones-disciplinas"></a>

### 10.2.8. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki), [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki), [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) y [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) reutilizan directamente el lenguaje de frames, poses y transformaciones.

<a id="10-2-9-siguiente-lectura"></a>

### 10.2.9. Siguiente lectura recomendada

Continúa con [10.3. Procedimiento recomendado para resolver problemas de frames](#10-3-procedimiento-recomendado-para-resolver-problemas-de-frames).

<a id="10-3-procedimiento-recomendado-para-resolver-problemas-de-frames"></a>

## 10.3. Procedimiento recomendado para resolver problemas de frames

Un procedimiento sistemático basado en identificar frames, escribir la notación, componer con orden y validar propiedades reduce drásticamente los errores en problemas de transformaciones.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["10.3. Procedimiento recomendado para resolver problemas de frames"]
    A --> N1["10.3.1. Identificar objetos y frames"]
    A --> N2["10.3.2. Escribir la notación antes de multiplicar"]
    A --> N3["10.3.3. Verificar propiedades"]
    A --> N4["10.3.4. Validar con un caso fácil"]
```


<a id="10-3-1-identificar-objetos"></a>

### 10.3.1. Identificar objetos y frames

Antes de escribir matrices:

1. listar los frames implicados;
2. identificar en qué frame está expresado cada punto;
3. indicar el frame final deseado;
4. dibujar una cadena simple entre frames.

<a id="10-3-2-escribir-notacion"></a>

### 10.3.2. Escribir la notación antes de multiplicar

Si queremos pasar de C a A pasando por B:

```math
{}^{A}p
=
{}^{A}T_{B}
{}^{B}T_{C}
{}^{C}p.
```

La cancelación de índices es una comprobación inmediata del orden.

<a id="10-3-3-verificar-matrices"></a>

### 10.3.3. Verificar propiedades

Para transformaciones rígidas:

- comprobar dimensiones;
- comprobar última fila homogénea;
- verificar $R^TR\approx I$;
- verificar $\det(R)\approx1$;
- si se usa cuaternión, verificar norma $\approx1$.

<a id="10-3-4-validar-ejemplo-simple"></a>

### 10.3.4. Validar con un caso fácil

Antes de probar una escena compleja, usar:

- identidad;
- traslación pura;
- rotación de $90^\circ$ alrededor de un eje;
- un punto situado sobre un eje conocido.

Si el resultado no coincide con la intuición, probablemente existe un error de convención u orden.

> 🧪 **Código pendiente (Python):** crear una pequeña batería de tests para matrices de transformación: identidad, inversión, composición, puntos/direcciones y validez de $SO(3)$/$SE(3)$.

<a id="10-3-5-ideas-importantes"></a>

### 10.3.5. Ideas importantes

- Un procedimiento sistemático basado en identificar frames, escribir la notación, componer con orden y validar propiedades reduce drásticamente los errores en problemas de transformaciones.
- Para dominar el subapartado conviene relacionar entre sí **Identificar objetos y frames**, **Escribir la notación antes de multiplicar**, **Verificar propiedades**, **Validar con un caso fácil**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="10-3-6-errores-comunes"></a>

### 10.3.6. Errores comunes

- Confundir el objeto geométrico con el vector de coordenadas que lo representa.
- Omitir el frame de referencia y operar con coordenadas cuyo significado no está bien definido.

<a id="10-3-7-mini-resumen"></a>

### 10.3.7. Mini resumen

Un procedimiento sistemático basado en identificar frames, escribir la notación, componer con orden y validar propiedades reduce drásticamente los errores en problemas de transformaciones.

<a id="10-3-8-conexiones-otros-apartados"></a>

### 10.3.8. Conexiones con otros apartados

- [10.2. Errores conceptuales frecuentes](#10-2-errores-conceptuales-frecuentes) — aporta el contexto inmediatamente anterior para entender este concepto.
- [10.4. Conexiones con otras materias de robótica](#10-4-conexiones-con-otras-materias-de-robotica) — continúa la progresión conceptual a partir de este resultado.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="10-3-9-relaciones-disciplinas"></a>

### 10.3.9. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki), [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki), [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) y [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) reutilizan directamente el lenguaje de frames, poses y transformaciones.

<a id="10-3-10-siguiente-lectura"></a>

### 10.3.10. Siguiente lectura recomendada

Continúa con [10.4. Conexiones con otras materias de robótica](#10-4-conexiones-con-otras-materias-de-robotica).

<a id="10-4-conexiones-con-otras-materias-de-robotica"></a>

## 10.4. Conexiones con otras materias de robótica

Las matrices de transformación son un lenguaje común entre manipuladores, SLAM, visión por computador y ROS 2, por lo que dominar frames y poses facilita conectar todas esas disciplinas.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["10.4. Conexiones con otras materias de robótica"]
    A --> N1["10.4.1. Robótica de manipuladores"]
    A --> N2["10.4.2. SLAM y estimación de estado"]
    A --> N3["10.4.3. Visión por computador"]
    A --> N4["10.4.4. ROS 2"]
```


<a id="10-4-1-manipuladores"></a>

### 10.4.1. Robótica de manipuladores

Las matrices homogéneas son la base para describir la pose relativa entre eslabones. En una futura wiki de manipuladores se desarrollarán:

- parámetros Denavit–Hartenberg;
- cinemática directa;
- cinemática inversa;
- Jacobianos;
- singularidades cinemáticas.

Aquí solo se establece la geometría de transformación necesaria para comprender esas herramientas.

<a id="10-4-2-slam-y-estimacion"></a>

### 10.4.2. SLAM y estimación de estado

En SLAM y odometría se estiman poses y transformaciones relativas. $SO(3)$, $SE(3)$ y sus álgebras permiten expresar errores locales, componer estados y formular optimizaciones sobre poses.

<a id="10-4-3-vision"></a>

### 10.4.3. Visión por computador

La pose de cámara transforma puntos entre mundo y cámara, mientras la geometría proyectiva lleva esos puntos al plano imagen. Homografías, calibración y reconstrucción 3D reutilizan continuamente coordenadas homogéneas y transformaciones de frame.

<a id="10-4-4-ros2"></a>

### 10.4.4. ROS 2

TF2 convierte la teoría de frames en una infraestructura distribuida: distintos nodos publican relaciones locales y otros nodos consultan transformaciones compuestas sin conocer toda la cadena.

```mermaid
flowchart LR
    M["Matrices de transformación"]
    M --> A["Manipuladores"]
    M --> B["SLAM"]
    M --> C["Visión 3D"]
    M --> D["ROS 2 TF2"]
    M --> E["Navegación"]
    B --> F["SO(3) / SE(3) / Lie"]
    C --> G["Homografías y cámaras"]
    D --> H["Árbol de frames"]
```

<a id="10-4-5-ideas-importantes"></a>

### 10.4.5. Ideas importantes

- Las matrices de transformación son un lenguaje común entre manipuladores, SLAM, visión por computador y ROS 2, por lo que dominar frames y poses facilita conectar todas esas disciplinas.
- Para dominar el subapartado conviene relacionar entre sí **Robótica de manipuladores**, **SLAM y estimación de estado**, **Visión por computador**, **ROS 2**.
- Antes de aplicar una fórmula, conserva explícitamente la convención de vectores columna y el significado geométrico de cada objeto.

<a id="10-4-6-errores-comunes"></a>

### 10.4.6. Errores comunes

- Aplicar la fórmula sin identificar primero qué representa cada matriz y cada vector.
- Cambiar de convención a mitad del cálculo sin hacerlo explícito.

<a id="10-4-7-mini-resumen"></a>

### 10.4.7. Mini resumen

Las matrices de transformación son un lenguaje común entre manipuladores, SLAM, visión por computador y ROS 2, por lo que dominar frames y poses facilita conectar todas esas disciplinas.

<a id="10-4-8-conexiones-otros-apartados"></a>

### 10.4.8. Conexiones con otros apartados

- [10.3. Procedimiento recomendado para resolver problemas de frames](#10-3-procedimiento-recomendado-para-resolver-problemas-de-frames) — aporta el contexto inmediatamente anterior para entender este concepto.
- [10.5. Mini resumen del apartado y cierre final](#10-5-resumen-final) — continúa la progresión conceptual a partir de este resultado.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — reutiliza o amplía directamente la misma idea desde otra parte de la hoja.

<a id="10-4-9-relaciones-disciplinas"></a>

### 10.4.9. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki), [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki), [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) y [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) reutilizan directamente el lenguaje de frames, poses y transformaciones.

<a id="10-4-10-siguiente-lectura"></a>

### 10.4.10. Siguiente lectura recomendada

Continúa con [10.5. Mini resumen del apartado y cierre final](#10-5-resumen-final).

<a id="10-5-resumen-final"></a>

## 10.5. Mini resumen del apartado y cierre final

La idea transversal de toda la hoja es preguntar siempre qué se transforma, desde qué frame, hacia qué frame y con qué convención antes de realizar cualquier producto matricial.

**Mapa del subapartado:**

```mermaid
flowchart LR
    A["10.5. Mini resumen del apartado y cierre final"]
    A --> N1["10.5.1. Ideas clave"]
    A --> N2["10.5.2. Pregunta guía para cualquier problema"]
    A --> N3["10.5.3. Cierre"]
```


<a id="10-5-1-ideas-clave"></a>

### 10.5.1. Ideas clave

- Una matriz puede representar una transformación lineal o una relación entre bases/frames.
- Una transformación lineal mantiene el origen fijo; una traslación no es lineal.
- Las coordenadas homogéneas permiten integrar la traslación en una multiplicación matricial.
- Una matriz rígida $4\times4$ combina orientación y posición.
- ${}^{A}T_{B}$ debe interpretarse con frames explícitos: transforma coordenadas de B a A.
- La composición sigue el orden de los frames y no es conmutativa.
- La inversa de $[R,t]$ usa $R^T$ y $-R^Tt$.
- Euler, Rodrigues, cuaterniones y matrices son representaciones distintas de orientación con ventajas y limitaciones diferentes.
- $SO(3)$ modela orientaciones; $SE(3)$ modela poses rígidas; $so(3)$ y $se(3)$ proporcionan coordenadas locales útiles.
- Una homografía no es lo mismo que una pose rígida aunque ambas utilicen coordenadas homogéneas.
- TF2 implementa en ROS 2 la composición temporal de relaciones entre frames.

<a id="10-5-2-pregunta-guia"></a>

### 10.5.2. Pregunta guía para cualquier problema

Antes de operar, formula la pregunta así:

> **Tengo una cantidad expresada en el frame ___ y quiero expresarla en el frame ___. ¿Qué transformación convierte el primero en el segundo?**

Después escribe los índices de frames y deja que el álgebra determine el orden.

<a id="10-5-3-cierre"></a>

### 10.5.3. Cierre

Las matrices de transformación conectan álgebra lineal, geometría, visión y robótica. La habilidad más importante no es memorizar fórmulas, sino interpretar correctamente qué representa cada matriz. Una vez dominada esa lectura, conceptos posteriores como TF2, calibración extrínseca, SLAM o cinemática se convierten en aplicaciones de las mismas reglas fundamentales.

---

<a id="10-5-4-conexiones-otros-apartados"></a>

### 10.5.4. Conexiones con otros apartados

- [10.4. Conexiones con otras materias de robótica](#10-4-conexiones-con-otras-materias-de-robotica) — reúne las aplicaciones externas antes del cierre global.
- [5.3. Notación de transformaciones entre frames](#5-3-notacion-de-transformaciones-entre-frames) — concentra la notación de frames que sirve de regla de lectura para toda la hoja.
- [6.1. Composición de transformaciones homogéneas](#6-1-composicion-de-transformaciones-homogeneas) — muestra cómo esa notación se convierte en composición algebraica.

<a id="10-5-5-relaciones-disciplinas"></a>

### 10.5.5. Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki), [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki), [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) y [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos) reutilizan directamente el lenguaje de frames, poses y transformaciones.

<a id="10-5-6-siguiente-lectura"></a>

### 10.5.6. Siguiente lectura recomendada

Vuelve al [índice general](#indice) y, según el objetivo práctico, continúa en ROS 2/TF2, visión por computador, manipuladores o Grafos sin volver a duplicar aquí la teoría de transformaciones.

## ⬅️ Navegación de cierre

[⬆️ Volver al índice general](#indice)

[⬆️ Volver al inicio](#inicio)