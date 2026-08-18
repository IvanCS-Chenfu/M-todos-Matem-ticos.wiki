<a id="grafos-5"></a>

# Grafos (5)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **6.3** y reúne el temario hasta el apartado **6.8**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

## ➡️ Página siguiente

[Ir a la página 6 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))

---

<a id="indice-grafos-5"></a>

## 📑 Índice de esta quinta página

6. **Continuación de Graph SLAM y SLAM basado en grafos**
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](#6-6-asociacion-de-datos)
   - [6.7. Funciones robustas](#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)

---

<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

Un cierre de bucle aparece cuando el robot reconoce que ha regresado a un lugar visitado anteriormente.

En ese momento se añade una nueva restricción entre dos poses alejadas en el tiempo:

$$
x_i
\longleftrightarrow
x_j
$$

con:

$$
|i-j|\gg1
$$

Aunque ambas poses estén separadas por muchos pasos de odometría, pueden corresponder a posiciones cercanas en el espacio.

```text
separación temporal grande

proximidad espacial pequeña
```

La nueva arista permite detectar que la trayectoria odométrica acumuló deriva.

Antes del cierre:

```text
x0 ─ x1 ─ x2 ─ ... ─ xN
```

Después del cierre:

```text
x0 ─ x1 ─ x2 ─ ... ─ xN
╰─────────────────────╯
       loop closure
```

La optimización utiliza esa nueva información para redistribuir el error por toda la trayectoria.

$$
X^*
=
\arg\min_X
\left[
\sum_{(i,j)\in E_{\mathrm{odom}}}
e_{ij}^T\Omega_{ij}e_{ij}
+
\sum_{(i,j)\in E_{\mathrm{loop}}}
e_{ij}^T\Omega_{ij}e_{ij}
+
e_0^T\Omega_0e_0
\right]
$$

```mermaid
flowchart LR
    A["Observación actual"]
    B["Base de lugares anteriores"]
    C["Candidato de cierre"]
    D["Verificación geométrica"]
    E["Transformación relativa"]
    F["Arista de loop closure"]
    G["Optimización del pose graph"]
    H["Trayectoria corregida"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H

    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam"
```

El cierre de bucle tiene dos partes claramente diferenciadas:

```text
detección:
¿hemos estado aquí antes?

estimación geométrica:
¿qué transformación relaciona ambas poses?
```

Reconocer visualmente un lugar no es suficiente.

También es necesario comprobar que las observaciones son geométricamente compatibles antes de añadir la nueva arista al grafo.

---

### 6.3.1. Idea central

La odometría proporciona información local entre instantes consecutivos.

El cierre de bucle añade información global entre instantes alejados.

```text
odometría:
continuidad local

loop closure:
coherencia global
```

La nueva restricción no elimina el ruido de las mediciones.

Permite que el optimizador encuentre una trayectoria más coherente con todas ellas.

---

### 6.3.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir un cierre de bucle;
2. distinguir cierre de bucle y cierre de trayectoria;
3. explicar por qué la odometría acumula deriva;
4. identificar poses alejadas temporalmente;
5. identificar poses próximas espacialmente;
6. explicar el reconocimiento de lugares;
7. distinguir detección y verificación;
8. comprender la generación de candidatos;
9. interpretar una base de datos de lugares;
10. reconocer descriptores globales;
11. reconocer descriptores locales;
12. comprender un vocabulario visual;
13. explicar el papel de las características ORB;
14. interpretar correspondencias entre imágenes;
15. explicar la asociación de datos;
16. reconocer el aliasing perceptual;
17. definir un falso positivo;
18. definir un falso negativo;
19. explicar la consistencia temporal;
20. explicar la verificación geométrica;
21. estimar conceptualmente una transformación relativa;
22. interpretar un cierre en \(SE(2)\);
23. interpretar un cierre en \(SE(3)\);
24. construir un factor de loop closure;
25. definir su residuo;
26. interpretar su covarianza;
27. interpretar su matriz de información;
28. explicar cómo cambia la topología del grafo;
29. comprender la redundancia creada por el ciclo;
30. explicar la inconsistencia del ciclo;
31. comprender la redistribución del error;
32. explicar por qué no se corrige una sola pose;
33. interpretar múltiples cierres;
34. detectar cierres incompatibles;
35. comprender las funciones robustas;
36. reconocer kernels robustos;
37. comprender switchable constraints;
38. comprender dynamic covariance scaling;
39. distinguir front-end y back-end;
40. comprender cierres online;
41. relacionar cierres con keyframes;
42. conectar el concepto con ORB-SLAM3;
43. interpretar métricas de detección;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura antes/después;
47. planificar una animación completa;
48. conectar loop closure con Pose Graph SLAM;
49. conectar loop closure con asociación de datos;
50. conectar loop closure con robustez.

---

### 6.3.3. Qué es un cierre de bucle

Un cierre de bucle es una medición que relaciona la pose actual con una pose anterior correspondiente a un lugar ya visitado.

La arista puede escribirse como:

$$
z_{ij}^{\mathrm{loop}}
$$

y su predicción es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo compara ambas transformaciones.

---

### 6.3.4. Cierre de bucle y cierre de trayectoria

No son exactamente lo mismo.

#### Cierre de trayectoria

El robot termina físicamente cerca del punto inicial.

#### Cierre de bucle

El sistema detecta esa revisita y añade una restricción.

Puede existir cierre físico sin que el sistema lo reconozca.

También puede existir una detección falsa entre lugares distintos.

---

### 6.3.5. Por qué es necesario

La trayectoria construida solo con odometría puede terminar desplazada:

$$
\hat x_N
\neq
x_N^{\mathrm{real}}
$$

Si el robot vuelve al inicio:

$$
x_N^{\mathrm{real}}
\approx
x_0^{\mathrm{real}}
$$

pero la odometría produce:

$$
\hat x_N
\neq
\hat x_0
$$

la diferencia representa deriva acumulada.

---

### 6.3.6. Distancia temporal y distancia espacial

Dos poses consecutivas tienen poca separación temporal:

$$
|i-j|\approx1
$$

Un cierre de bucle conecta poses con:

$$
|i-j|\gg1
$$

pero cuya distancia espacial puede ser pequeña:

$$
\left\|
p_i-p_j
\right\|_2
\approx0
$$

Esta combinación permite crear una restricción de largo alcance.

---

### 6.3.7. Reconocimiento de lugares

El reconocimiento de lugares intenta responder:

```text
¿la observación actual corresponde
a un lugar que ya aparece
en la base de datos?
```

La entrada puede ser:

- una imagen;
- un conjunto de imágenes;
- un escaneo LiDAR;
- una nube de puntos;
- landmarks;
- una descripción semántica;
- una combinación de sensores.

---

### 6.3.8. Revisita

Una revisita ocurre cuando el robot observa de nuevo una región del entorno.

La apariencia puede haber cambiado por:

- iluminación;
- punto de vista;
- estación;
- clima;
- objetos móviles;
- personas;
- oclusiones;
- cambios estructurales.

El sistema debe reconocer el lugar pese a estas variaciones.

---

### 6.3.9. Base de datos de lugares

Los keyframes anteriores pueden almacenarse en una base de datos.

Cada entrada puede contener:

```text
identificador de keyframe

descriptor global

descriptores locales

landmarks observados

pose estimada

conexiones de covisibilidad

marca temporal
```

La observación actual se compara con esta base para recuperar candidatos.

---

### 6.3.10. Generación de candidatos

La detección completa no debería comparar exhaustivamente todas las observaciones con todas las anteriores cuando el mapa es grande.

Primero se genera un conjunto pequeño de candidatos:

$$
\mathcal{C}_t
=
\left\{
k_1,k_2,\ldots,k_m
\right\}
$$

Después se verifica cada candidato con pruebas más costosas.

---

### 6.3.11. Descriptor global

Un descriptor global resume una observación completa mediante un vector:

$$
d_t\in\mathbb{R}^D
$$

Dos observaciones se comparan mediante una distancia o similitud:

$$
s(d_t,d_k)
$$

Una similitud alta indica un posible cierre, pero no demuestra por sí sola que la geometría sea correcta.

---

### 6.3.12. Descriptores locales

Los descriptores locales representan regiones concretas de una imagen o nube de puntos.

Cada característica puede incluir:

```text
posición en la observación

orientación

escala

descriptor

respuesta

identificador de landmark
```

Las correspondencias locales permiten verificar la transformación entre dos lugares.

---

### 6.3.13. Características ORB

ORB combina:

```text
detección de puntos FAST

orientación

descriptor binario BRIEF orientado
```

Los descriptores binarios pueden compararse mediante distancia de Hamming.

En un sistema visual, las coincidencias ORB pueden utilizarse para:

- reconocimiento de lugares;
- asociación de landmarks;
- estimación de pose;
- verificación geométrica;
- relocalización.

---

### 6.3.14. Vocabulario visual

Un vocabulario visual agrupa descriptores locales en palabras visuales.

Cada imagen puede representarse mediante un histograma:

$$
h_t=
\begin{bmatrix}
w_1&w_2&\cdots&w_M
\end{bmatrix}
$$

Las imágenes con palabras similares se recuperan como candidatos.

La etapa se conoce habitualmente como:

```text
Bag of Visual Words
```

---

### 6.3.15. Puntuación de similitud

Para cada candidato se calcula una puntuación:

$$
s_{t,k}
$$

Se puede exigir:

$$
s_{t,k}>\tau_s
$$

donde:

$$
\tau_s
$$

es un umbral.

Un umbral bajo aumenta la sensibilidad, pero también puede aumentar los falsos positivos.

---

### 6.3.16. Asociación de datos

La asociación de datos determina qué elementos de la observación actual corresponden a elementos anteriores.

Por ejemplo:

$$
f_a^{(t)}
\longleftrightarrow
f_b^{(k)}
$$

La asociación puede realizarse entre:

- puntos visuales;
- líneas;
- planos;
- landmarks;
- segmentos LiDAR;
- objetos;
- lugares completos.

---

### 6.3.17. Alising perceptual

El aliasing perceptual aparece cuando lugares diferentes tienen apariencias similares.

Ejemplos:

- pasillos repetidos;
- puertas idénticas;
- fachadas similares;
- estanterías;
- aparcamientos;
- zonas industriales;
- habitaciones simétricas.

El sistema puede confundir dos lugares y proponer un cierre falso.

---

### 6.3.18. Falso positivo

Un falso positivo ocurre cuando el sistema acepta un cierre entre lugares distintos.

```text
lugar A
se interpreta como
lugar B
```

Este error es especialmente peligroso porque introduce una restricción global incorrecta.

Una sola arista falsa puede deformar gran parte del mapa.

---

### 6.3.19. Falso negativo

Un falso negativo ocurre cuando el robot revisita un lugar, pero el sistema no detecta el cierre.

La trayectoria conserva deriva, aunque el grafo no queda necesariamente corrompido.

En muchos sistemas es preferible perder algún cierre antes que aceptar uno incorrecto.

---

### 6.3.20. Consistencia temporal

Una detección aislada puede ser débil.

Puede exigirse que varios keyframes consecutivos recuperen candidatos coherentes:

```text
frame t:
candidato k

frame t+1:
candidato k+1

frame t+2:
candidato k+2
```

La coherencia temporal reduce coincidencias accidentales.

---

### 6.3.21. Consistencia de covisibilidad

En SLAM visual, los keyframes y landmarks forman una red de covisibilidad.

Un buen candidato de cierre suele estar respaldado por keyframes vecinos que observan landmarks relacionados.

La detección puede reforzarse utilizando:

- vecinos de covisibilidad;
- grupos de keyframes;
- landmarks compartidos;
- consistencia local del mapa.

---

### 6.3.22. Verificación geométrica

Después de recuperar un candidato se comprueba si las correspondencias admiten una transformación geométrica consistente.

El proceso puede incluir:

```text
establecer correspondencias

estimar una transformación

contar inliers

rechazar outliers

refinar la transformación

comprobar el error
```

Solo después se añade la arista al grafo.

---

### 6.3.23. RANSAC

RANSAC estima un modelo a partir de subconjuntos pequeños y cuenta cuántas correspondencias son compatibles.

El resultado separa:

```text
inliers:
correspondencias coherentes

outliers:
correspondencias incompatibles
```

Se puede exigir:

$$
N_{\mathrm{inliers}}
\ge
N_{\min}
$$

y:

$$
\frac{N_{\mathrm{inliers}}}{N_{\mathrm{matches}}}
\ge
\rho_{\min}
$$

---

### 6.3.24. Estimación de pose relativa en 2D

En un pose graph 2D, el cierre proporciona:

$$
z_{ij}^{\mathrm{loop}}
=
\begin{bmatrix}
\Delta x_{ij}\\
\Delta y_{ij}\\
\Delta\theta_{ij}
\end{bmatrix}
$$

La transformación puede obtenerse mediante:

- alineamiento de escaneos;
- landmarks 2D;
- balizas;
- correspondencias geométricas;
- información externa.

---

### 6.3.25. Estimación de pose relativa en 3D

En 3D, la medición pertenece a:

$$
SE(3)
$$

y contiene:

- tres componentes de traslación;
- tres grados de libertad de rotación.

La transformación puede estimarse mediante:

- PnP;
- matriz esencial;
- alineamiento de nubes;
- ICP;
- correspondencias 3D-3D;
- fusión visual-inercial.

---

### 6.3.26. PnP

Cuando existen puntos 3D conocidos y observaciones 2D actuales, PnP estima la pose de la cámara.

Las correspondencias son:

$$
P_j^{3D}
\longleftrightarrow
p_j^{2D}
$$

La pose se acepta si existe un número suficiente de inliers y un error de reproyección pequeño.

---

### 6.3.27. Matriz esencial

Con dos cámaras calibradas y correspondencias 2D-2D puede estimarse una matriz esencial:

$$
E
$$

que satisface:

$$
p_j'^TEp_j\approx0
$$

A partir de ella se recuperan una rotación y una dirección de traslación.

En sistemas monoculares, la escala puede requerir información adicional.

---

### 6.3.28. Alineamiento de escaneos

En SLAM LiDAR, dos observaciones pueden alinearse buscando una transformación:

$$
T_{ij}
$$

que minimice la distancia entre puntos o superficies correspondientes.

Un cierre puede verificarse mediante:

- ICP;
- Generalized ICP;
- NDT;
- correspondencias de características;
- registro sobre submapas.

---

### 6.3.29. Medición de loop closure

Una vez verificada la geometría se obtiene:

$$
z_{ij}^{\mathrm{loop}}
$$

La medición debe almacenarse con:

```text
pose origen

pose destino

transformación relativa

covarianza

matriz de información

calidad

número de inliers

método de verificación
```

---

### 6.3.30. Factor de cierre de bucle

El factor conecta dos variables:

$$
x_i
$$

y:

$$
x_j
$$

Su predicción es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo geométrico puede escribirse como:

$$
e_{ij}^{\mathrm{loop}}
=
\operatorname{Log}
\left[
\left(
z_{ij}^{\mathrm{loop}}
\right)^{-1}
\oplus
x_i^{-1}
\oplus
x_j
\right]
$$

---

### 6.3.31. Incertidumbre del cierre

La medición no debe considerarse exacta.

Se asocia una covarianza:

$$
\Sigma_{ij}^{\mathrm{loop}}
$$

La incertidumbre puede depender de:

- número de correspondencias;
- distribución espacial;
- error de reproyección;
- geometría observada;
- solapamiento de escaneos;
- degeneración;
- calidad de calibración.

---

### 6.3.32. Matriz de información del cierre

La información es:

$$
\Omega_{ij}^{\mathrm{loop}}
=
\left(
\Sigma_{ij}^{\mathrm{loop}}
\right)^{-1}
$$

Una información demasiado alta obliga al optimizador a satisfacer el cierre casi exactamente.

Si la medición es incorrecta, esto puede deformar gravemente el grafo.

---

### 6.3.33. Coste del cierre

La contribución cuadrática es:

$$
F_{ij}^{\mathrm{loop}}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

El coste total combina:

$$
F(X)
=
F_{\mathrm{prior}}
+
F_{\mathrm{odom}}
+
F_{\mathrm{loop}}
$$

La solución equilibra todas las restricciones según sus incertidumbres.

---

### 6.3.34. Cambio topológico del grafo

Antes del cierre, una trayectoria odométrica suele formar un árbol.

En una cadena:

$$
|E|=|V|-1
$$

Al añadir una arista de cierre:

$$
|E|=|V|
$$

aparece al menos un ciclo.

La nueva redundancia permite comparar caminos alternativos entre poses.

---

### 6.3.35. Inconsistencia del ciclo

En un ciclo ideal, la composición de mediciones debería aproximar la identidad:

$$
z_{01}
\oplus
z_{12}
\oplus
\cdots
\oplus
z_{N0}
\approx
I
$$

La deriva produce:

$$
z_{01}
\oplus
z_{12}
\oplus
\cdots
\oplus
z_{N0}
\neq
I
$$

La optimización intenta repartir esa inconsistencia.

---

### 6.3.36. Redistribución del error

El cierre no indica qué pose individual es la responsable.

La deriva procede de muchas mediciones.

Por ello, la corrección debe distribuirse.

```text
antes:
error concentrado visualmente
entre final e inicio

después:
pequeñas modificaciones
a lo largo de la trayectoria
```

---

### 6.3.37. Por qué no se mueve solo la última pose

Supongamos:

```text
xN-2 ─ xN-1 ─ xN
```

Si únicamente se desplaza $x_N$, la última odometría deja de cumplirse:

$$
e_{N-1,N}^{\mathrm{odom}}
$$

aumenta.

Al mover varias poses gradualmente, los residuos odométricos permanecen pequeños y el cierre se satisface mejor.

---

### 6.3.38. Múltiples cierres

Un recorrido largo puede producir:

$$
E_{\mathrm{loop}}
=
\left\{
(i_1,j_1),
(i_2,j_2),
\ldots
\right\}
$$

Los cierres compatibles refuerzan la geometría global.

También pueden:

- conectar submapas;
- reducir incertidumbre;
- estabilizar orientación;
- recuperar escala;
- mejorar relocalización.

---

### 6.3.39. Consistencia entre cierres

Dos cierres pueden ser individualmente plausibles, pero mutuamente incompatibles.

Se pueden comprobar ciclos formados por varias aristas:

$$
z_{ab}
\oplus
z_{bc}
\oplus
z_{ca}
\approx
I
$$

Una inconsistencia grande sugiere:

- asociación incorrecta;
- transformación mal estimada;
- covarianza inadecuada;
- calibración incorrecta.

---

### 6.3.40. Funciones de coste robustas

El coste cuadrático crece como:

$$
s
=
e^T\Omega e
$$

Un outlier grande puede dominar la optimización.

Una función robusta sustituye:

$$
s
$$

por:

$$
\rho(s)
$$

de modo que los residuos extremos tengan menos influencia.

---

### 6.3.41. Kernels robustos

Algunos kernels habituales son:

- Huber;
- Cauchy;
- Tukey;
- Geman-McClure;
- DCS.

Con Huber:

$$
\rho(s)
=
\begin{cases}
s,& \sqrt{s}\le\delta\\
2\delta\sqrt{s}-\delta^2,& \sqrt{s}>\delta
\end{cases}
$$

Los residuos pequeños siguen siendo casi cuadráticos.

Los residuos grandes se penalizan con menor crecimiento.

---

### 6.3.42. Switchable constraints

Una restricción conmutable introduce una variable:

$$
s_{ij}\in[0,1]
$$

que controla la influencia del cierre.

El residuo puede escribirse como:

$$
s_{ij}e_{ij}
$$

Si el cierre es coherente:

$$
s_{ij}\approx1
$$

Si resulta incompatible:

$$
s_{ij}\approx0
$$

---

### 6.3.43. Dynamic Covariance Scaling

Dynamic Covariance Scaling reduce dinámicamente el peso de una restricción cuando su residuo es demasiado grande.

Conceptualmente:

$$
\Omega_{ij}^{\mathrm{efectiva}}
=
w_{ij}\Omega_{ij}
$$

con:

$$
0\le w_{ij}\le1
$$

Un cierre coherente mantiene un peso alto.

Un posible outlier recibe un peso menor.

---

### 6.3.44. Errores comunes

#### Añadir una arista solo por similitud visual

La similitud genera candidatos, no una prueba geométrica.

#### No comprobar inliers

Un conjunto pequeño de coincidencias puede ser accidental.

#### Utilizar una covarianza arbitrariamente pequeña

El cierre dominará toda la optimización.

#### No diferenciar detección y estimación

Reconocer el lugar y calcular la transformación son tareas distintas.

#### Aceptar lugares repetitivos

El aliasing perceptual puede producir falsos positivos.

#### No usar separación temporal mínima

Keyframes consecutivos pueden parecerse sin constituir un cierre útil.

#### No comprobar consistencia temporal

Una detección aislada puede ser inestable.

#### No comprobar consistencia de covisibilidad

Los vecinos del candidato también deberían ser razonables.

#### Añadir la arista con el sentido invertido

Debe respetarse la convención origen-destino.

#### Mezclar sistemas de referencia

La medición relativa debe expresarse en el marco esperado.

#### No normalizar ángulos

Pueden aparecer residuos cercanos a \(2\pi\).

#### Optimizar sin prior

El sistema conserva libertad de gauge.

#### Corregir solo la última pose

Se rompen las restricciones de odometría.

#### No utilizar robustez

Un único cierre falso puede corromper el mapa.

#### Evaluar únicamente el coste total

También deben revisarse residuos por tipo de factor.

#### No conservar la trayectoria anterior

La comparación antes/después es necesaria.

#### Confundir cierre real con cierre detectado

El robot puede regresar sin que el sistema lo reconozca.

#### Confiar únicamente en el ground truth

El ground truth sirve para evaluar, no para crear el cierre en una ejecución real.

#### No revisar degeneraciones geométricas

Algunas configuraciones no permiten estimar bien todos los grados de libertad.

#### Aceptar una mejora de cierre que empeore todo el mapa

Deben comprobarse coste, RMSE, odometría y consistencia global.

---

### 6.3.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `03_loop_closure.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/03_loop_closure.py)

El programa simula el proceso completo de cierre de bucle:

```text
trayectoria real cerrada

odometría con deriva

base de lugares anteriores

generación de candidatos

candidato falso por aliasing perceptual

candidato verdadero

verificación geométrica mediante RANSAC

creación de la arista de loop closure

optimización robusta del pose graph
```

El ejemplo contiene:

```text
25 poses

24 restricciones de odometría

1 prior sobre x0

5 candidatos recuperados

1 candidato verdadero aceptado

1 candidato falso destacado

1 arista de loop closure

100 estados didácticos
```

La estructura antes de aceptar el cierre es:

```text
prior ─ x0 ─ x1 ─ x2 ─ ... ─ x23 ─ x24
```

Después de verificar el lugar inicial se añade:

```text
prior ─ x0 ─ x1 ─ x2 ─ ... ─ x23 ─ x24
          ╲____________________________╱
                     loop
```

Los parámetros deterministas son:

```python
# ---------------------------------------------------------------------------

NUMERO_POSES = 25
INDICE_CANDIDATO_FALSO = 8
SEPARACION_TEMPORAL_MINIMA = 8
UMBRAL_SIMILITUD = 0.93
UMBRAL_INLIER = 0.065
MINIMO_INLIERS = 24
MINIMA_FRACCION_INLIERS = 0.55
MAXIMO_RMSE_GEOMETRICO = 0.050
EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 35
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER_LOOP = 15.0

SIGMAS_PRIOR = np.array([0.015, 0.015, np.deg2rad(0.35)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.085, 0.075, np.deg2rad(2.0)], dtype=float)
SIGMAS_CIERRE = np.array([0.040, 0.040, np.deg2rad(0.9)], dtype=float)

SESGO_ESCALA = 1.010
SESGO_LATERAL = 0.008
SESGO_ANGULAR_GRADOS = 0.31


```

No se utilizan números aleatorios. Todas las correspondencias, outliers, candidatos, iteraciones y métricas son reproducibles.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función transforma cualquier ángulo al intervalo:

$$
[-\pi,\pi)
$$

Esto evita discontinuidades al comparar orientaciones equivalentes.

---

#### Validación de una pose

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

Cada pose 2D se representa mediante:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

La función exige tres componentes finitas y normaliza la orientación.

---

#### Validación de una trayectoria

```python
def validar_trayectoria(trayectoria, nombre="trayectoria"):
    """Valida una colección de poses con forma (N, 3)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if len(trayectoria) < 2:
        raise ValueError(f"{nombre} debe contener al menos dos poses.")
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = trayectoria.copy()
    resultado[:, 2] = np.array(
        [normalizar_angulo(valor) for valor in resultado[:, 2]],
        dtype=float,
    )
    return resultado
```

Una trayectoria debe tener forma:

$$
X\in\mathbb{R}^{N\times3}
$$

Cada fila contiene una pose completa.

---

#### Conversión de pose a matriz de $SE(2)$

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

La pose se representa mediante:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

---

#### Conversión de matriz a pose

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

La orientación se recupera mediante:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

También se valida la estructura homogénea de la matriz.

---

#### Composición de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

La composición geométrica es:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

---

#### Inversión de una pose

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

Para:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

se utiliza:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Movimiento relativo

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

La relación entre dos poses es:

$$
z_{ij}
=
x_i^{-1}\oplus x_j
$$

Esta es la magnitud almacenada por las aristas de odometría y cierre.

---

#### Aplicación de incrementos locales

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica una perturbación local por la derecha."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento"),
    )
```

La actualización utilizada por la optimización es:

$$
x_i^{\mathrm{nuevo}}
=
x_i\oplus\Delta x_i
$$

---

#### Transformación de puntos

```python
def transformar_puntos_se2(pose, puntos):
    """Aplica una transformación de SE(2) a puntos 2D."""

    pose = validar_pose(pose)
    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    if not np.all(np.isfinite(puntos)):
        raise ValueError("Los puntos deben ser finitos.")

    c = np.cos(pose[2])
    s = np.sin(pose[2])
    rotacion = np.array([[c, -s], [s, c]], dtype=float)
    return puntos @ rotacion.T + pose[:2]
```

Una correspondencia geométrica utiliza conjuntos de puntos 2D.

Para una pose:

$$
T=(R,t)
$$

cada punto se transforma mediante:

$$
p'=Rp+t
$$

Esta función se utiliza para evaluar las hipótesis de RANSAC.

---

#### Covarianza diagonal

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (3,):
        raise ValueError("Se requieren tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

A partir de:

$$
\sigma=
\begin{bmatrix}
\sigma_x\\
\sigma_y\\
\sigma_\theta
\end{bmatrix}
$$

se construye:

$$
\Sigma=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

---

#### Matriz de información

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una covarianza 3x3."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma 3x3.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

La información es:

$$
\Omega=\Sigma^{-1}
$$

La función comprueba que la covarianza sea simétrica y definida positiva.

---

#### Creación de la trayectoria real

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria cerrada con forma de cuadrado redondeado."""

    numero_poses = int(numero_poses)
    if numero_poses < 17:
        raise ValueError("Se requieren al menos diecisiete poses.")

    parametro = np.linspace(0.0, 2.0 * np.pi, numero_poses, dtype=float)
    coseno = np.cos(parametro)
    seno = np.sin(parametro)

    # Superelipse con exponente 4: cuadrado suave sin esquinas discontinuas.
    x = 4.6 * np.sign(coseno) * np.sqrt(np.abs(coseno))
    y = 3.5 * np.sign(seno) * np.sqrt(np.abs(seno))

    x -= x[0]
    y -= y[0]

    dx = np.gradient(x)
    dy = np.gradient(y)
    theta = np.arctan2(dy, dx)

    trayectoria = np.column_stack((x, y, theta))
    trayectoria[-1] = trayectoria[0]
    return validar_trayectoria(trayectoria, "trayectoria real")
```

La trayectoria utiliza una superelipse con exponente cuatro.

Las posiciones se calculan como:

$$
x(s)
=
4.6\operatorname{sign}(\cos s)
\sqrt{|\cos s|}
$$

$$
y(s)
=
3.5\operatorname{sign}(\sin s)
\sqrt{|\sin s|}
$$

con:

$$
s\in[0,2\pi]
$$

La forma se aproxima a un cuadrado de esquinas redondeadas.

La orientación se obtiene a partir del gradiente de las posiciones.

La última pose se iguala exactamente a la primera:

$$
x_{24}^{\mathrm{real}}
=
x_0^{\mathrm{real}}
$$

Por tanto, el robot regresa físicamente al inicio.

---

#### Creación de la odometría con deriva

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva de escala, lateral y angular."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.0035 * np.sin(0.43 * indice)
        error_longitudinal = 0.0045 * np.cos(0.29 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.61 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + 0.10 * np.sin(0.35 * indice)
            + 0.04 * np.cos(0.21 * indice)
        )

        medida = validar_pose(
            np.array(
                [
                    ideal[0] * escala + error_longitudinal,
                    ideal[1] + error_lateral,
                    ideal[2] + error_angular,
                ],
                dtype=float,
            ),
            f"odometría {indice - 1}-{indice}",
        )

        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": np.asarray(ideales, dtype=float),
        "measured": np.asarray(medidas, dtype=float),
    }
```

La medición ideal es:

$$
z_{i-1,i}^{\mathrm{ideal}}
=
\left(
x_{i-1}^{\mathrm{real}}
\right)^{-1}
\oplus
x_i^{\mathrm{real}}
$$

La medida incorpora errores deterministas de escala, traslación lateral y orientación.

El factor de escala es:

$$
s_i
=
1.010
+
0.0035\sin(0.43i)
$$

El error longitudinal es:

$$
e_{x,i}
=
0.0045\cos(0.29i)
$$

El error lateral es:

$$
e_{y,i}
=
0.008
+
0.004\sin(0.61i)
$$

El error angular es:

$$
e_{\theta,i}
=
\operatorname{rad}
\left(
0.31
+
0.10\sin(0.35i)
+
0.04\cos(0.21i)
\right)
$$

---

#### Integración de la odometría

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de mediciones relativas."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")

    poses = [pose_inicial.copy()]
    for medicion in mediciones:
        poses.append(componer_poses_se2(poses[-1], medicion))
    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

La estimación inicial se obtiene mediante:

$$
x_i^{(0)}
=
x_{i-1}^{(0)}
\oplus
\tilde z_{i-1,i}
$$

La trayectoria conserva continuidad local, pero termina separada del origen.

---

#### Normalización de descriptores

```python
def _normalizar_vector(vector):
    """Normaliza un vector y evita divisiones por cero."""

    vector = np.asarray(vector, dtype=float)
    norma = float(np.linalg.norm(vector))
    if norma <= 1e-12:
        raise ValueError("No se puede normalizar un vector nulo.")
    return vector / norma
```

Los descriptores se normalizan con norma euclídea:

$$
\hat d
=
\frac{d}{\|d\|_2}
$$

Así, la similitud puede calcularse mediante producto escalar.

---

#### Descriptor de lugar

```python
def crear_descriptor_lugar(pose):
    """Crea un descriptor global determinista a partir de una pose real."""

    x, y, theta = validar_pose(pose)
    descriptor = np.array(
        [
            np.cos(0.31 * x),
            np.sin(0.27 * y),
            np.cos(theta),
            np.sin(theta),
            np.cos(0.17 * x + 0.23 * y),
            np.sin(0.21 * x - 0.19 * y),
            np.cos(0.13 * x * y),
            1.0,
        ],
        dtype=float,
    )
    return _normalizar_vector(descriptor)
```

Cada pose real produce un descriptor global determinista de ocho componentes.

El descriptor combina funciones trigonométricas de:

```text
posición x

posición y

orientación

combinaciones de posición
```

No pretende reproducir un descriptor visual real, sino representar de forma controlada una base de reconocimiento de lugares.

---

#### Base de lugares

```python
def crear_base_lugares(trayectoria_real):
    """Crea una base de keyframes con un alias visual controlado."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    descriptores = np.asarray(
        [crear_descriptor_lugar(pose) for pose in trayectoria_real],
        dtype=float,
    )

    # x8 se hace visualmente similar a x0 para simular aliasing perceptual.
    descriptores[INDICE_CANDIDATO_FALSO] = _normalizar_vector(
        0.90 * descriptores[0]
        + 0.10 * descriptores[INDICE_CANDIDATO_FALSO]
    )

    return [
        {
            "index": indice,
            "name": f"x{indice}",
            "descriptor": descriptor.copy(),
            "pose": trayectoria_real[indice].copy(),
        }
        for indice, descriptor in enumerate(descriptores)
    ]
```

La base contiene una entrada por keyframe:

```text
name

index

pose

descriptor
```

El descriptor de `x8` se modifica para hacerlo visualmente parecido a `x0`.

Esto crea un caso de aliasing perceptual:

```text
x8:
similitud visual alta

geometría:
incompatible
```

---

#### Similitud entre lugares

```python
def calcular_similitud_lugares(descriptor_a, descriptor_b):
    """Calcula similitud coseno entre dos descriptores."""

    descriptor_a = _normalizar_vector(descriptor_a)
    descriptor_b = _normalizar_vector(descriptor_b)
    return float(np.clip(descriptor_a @ descriptor_b, -1.0, 1.0))
```

La similitud utiliza el producto escalar entre descriptores normalizados:

$$
s(d_a,d_b)
=
\hat d_a^T\hat d_b
$$

Los valores cercanos a uno indican apariencia similar.

---

#### Generación de candidatos

```python
def generar_candidatos_loop(
    base_lugares,
    indice_actual,
    separacion_minima=SEPARACION_TEMPORAL_MINIMA,
    maximo_candidatos=5,
):
    """Recupera candidatos visuales respetando una separación temporal."""

    indice_actual = int(indice_actual)
    if not 0 <= indice_actual < len(base_lugares):
        raise ValueError("El índice actual no pertenece a la base.")

    descriptor_actual = base_lugares[indice_actual]["descriptor"]
    candidatos = []

    for entrada in base_lugares:
        indice = entrada["index"]
        separacion = abs(indice_actual - indice)
        if indice == indice_actual or separacion < separacion_minima:
            continue

        similitud = calcular_similitud_lugares(
            descriptor_actual,
            entrada["descriptor"],
        )
        candidatos.append(
            {
                "index": indice,
                "name": entrada["name"],
                "similarity": similitud,
                "temporal_separation": separacion,
                "passes_similarity": similitud >= UMBRAL_SIMILITUD,
            }
        )

    candidatos.sort(key=lambda item: (-item["similarity"], item["index"]))
    return candidatos[: int(maximo_candidatos)]
```

La observación actual se compara con las entradas anteriores.

Un lugar puede convertirse en candidato si cumple:

$$
s(d_t,d_k)
\ge
0.93
$$

y:

$$
|t-k|
\ge
8
$$

La separación temporal mínima evita considerar poses cercanas como cierres globales.

---

#### Patrón de puntos para correspondencias

```python
def crear_puntos_base_correspondencias(numero=44):
    """Crea un patrón 2D no degenerado para la verificación geométrica."""

    numero = int(numero)
    if numero < 8:
        raise ValueError("Se requieren al menos ocho puntos.")

    indices = np.arange(numero, dtype=float)
    angulos = 2.0 * np.pi * indices / numero
    radios = 1.1 + 0.38 * np.sin(3.0 * angulos) + 0.17 * np.cos(5.0 * angulos)
    return np.column_stack(
        (
            radios * np.cos(angulos) + 0.18 * np.sin(2.0 * angulos),
            0.82 * radios * np.sin(angulos) + 0.12 * np.cos(4.0 * angulos),
        )
    )
```

La función crea un patrón determinista de puntos 2D.

Este patrón actúa como un conjunto de características locales observadas en un lugar.

---

#### Correspondencias sintéticas

```python
def crear_correspondencias_sinteticas(indice_candidato, indice_actual):
    """Crea correspondencias con inliers para x0 y aliasing para x8."""

    indice_candidato = int(indice_candidato)
    indice_actual = int(indice_actual)
    puntos_actuales = crear_puntos_base_correspondencias(44)
    indices = np.arange(len(puntos_actuales), dtype=float)

    ruido_actual = 0.004 * np.column_stack(
        (np.sin(0.73 * indices), np.cos(0.51 * indices))
    )
    puntos_actuales = puntos_actuales + ruido_actual

    if indice_candidato == 0 and indice_actual == NUMERO_POSES - 1:
        transformacion_real = np.array(
            [0.018, -0.012, np.deg2rad(0.18)],
            dtype=float,
        )
        puntos_candidato = transformar_puntos_se2(
            transformacion_real,
            puntos_actuales,
        )
        puntos_candidato += 0.0045 * np.column_stack(
            (np.cos(0.47 * indices), np.sin(0.59 * indices))
        )

        # Ocho correspondencias se convierten en outliers deterministas.
        outlier_indices = np.array([3, 8, 13, 18, 24, 29, 35, 40], dtype=int)
        puntos_candidato[outlier_indices] += np.column_stack(
            (
                0.55 + 0.08 * np.sin(outlier_indices),
                -0.48 + 0.07 * np.cos(outlier_indices),
            )
        )
    else:
        # Un lugar visualmente parecido, pero geométricamente incompatible.
        angulo = 0.83
        puntos_candidato = np.column_stack(
            (
                1.25 * np.sin(1.71 * indices + angulo),
                0.95 * np.cos(1.29 * indices - 0.4),
            )
        )
        puntos_candidato += 0.18 * np.column_stack(
            (np.sin(0.37 * indices), np.cos(0.43 * indices))
        )

    return {
        "source_points": puntos_actuales,
        "target_points": puntos_candidato,
    }
```

Para el candidato verdadero se generan:

```text
44 correspondencias

36 inliers

8 outliers deterministas
```

Los outliers se desplazan de forma controlada.

Para el falso candidato se crea una geometría incompatible aunque su descriptor global sea muy parecido.

---

#### Estimación rígida 2D

```python
def estimar_transformacion_rigida_2d(puntos_origen, puntos_destino):
    """Estima la transformación rígida 2D por SVD."""

    puntos_origen = np.asarray(puntos_origen, dtype=float)
    puntos_destino = np.asarray(puntos_destino, dtype=float)
    if puntos_origen.shape != puntos_destino.shape:
        raise ValueError("Los conjuntos de puntos deben tener la misma forma.")
    if puntos_origen.ndim != 2 or puntos_origen.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    if len(puntos_origen) < 2:
        raise ValueError("Se requieren al menos dos correspondencias.")

    centro_origen = np.mean(puntos_origen, axis=0)
    centro_destino = np.mean(puntos_destino, axis=0)
    origen_centrado = puntos_origen - centro_origen
    destino_centrado = puntos_destino - centro_destino

    matriz = origen_centrado.T @ destino_centrado
    u, _, vt = np.linalg.svd(matriz)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1] *= -1.0
        rotacion = vt.T @ u.T

    traslacion = centro_destino - rotacion @ centro_origen
    theta = np.arctan2(rotacion[1, 0], rotacion[0, 0])
    return validar_pose(np.array([traslacion[0], traslacion[1], theta]))
```

La transformación se estima mediante SVD.

Primero se calculan los centroides:

$$
\bar p
=
\frac{1}{N}
\sum_i p_i
$$

$$
\bar q
=
\frac{1}{N}
\sum_i q_i
$$

Después:

$$
M
=
\sum_i
(p_i-\bar p)
(q_i-\bar q)^T
$$

La SVD permite obtener una rotación rígida.

La traslación es:

$$
t
=
\bar q-R\bar p
$$

---

#### Error de correspondencias

```python
def calcular_errores_correspondencias(transformacion, origen, destino):
    """Calcula errores euclídeos por correspondencia."""

    predichos = transformar_puntos_se2(transformacion, origen)
    destino = np.asarray(destino, dtype=float)
    return np.linalg.norm(predichos - destino, axis=1)
```

Para cada correspondencia:

$$
p_i
\longleftrightarrow
q_i
$$

se calcula:

$$
e_i
=
\left\|
T p_i-q_i
\right\|_2
$$

Una correspondencia es inlier si:

$$
e_i\le0.065\ \text{m}
$$

---

#### Verificación geométrica mediante RANSAC

```python
def verificar_candidato_geometricamente(
    indice_candidato,
    indice_actual,
    umbral_inlier=UMBRAL_INLIER,
):
    """Ejecuta un RANSAC determinista para aceptar o rechazar un candidato."""

    correspondencias = crear_correspondencias_sinteticas(
        indice_candidato,
        indice_actual,
    )
    origen = correspondencias["source_points"]
    destino = correspondencias["target_points"]

    mejor_mascara = None
    mejor_transformacion = None
    mejor_numero = -1
    mejor_rmse = float("inf")

    # Dos correspondencias bastan para proponer una transformación rígida 2D.
    for i in range(len(origen) - 1):
        for j in range(i + 1, len(origen)):
            if np.linalg.norm(origen[i] - origen[j]) < 0.25:
                continue
            if np.linalg.norm(destino[i] - destino[j]) < 0.25:
                continue

            propuesta = estimar_transformacion_rigida_2d(
                origen[[i, j]],
                destino[[i, j]],
            )
            errores = calcular_errores_correspondencias(
                propuesta,
                origen,
                destino,
            )
            mascara = errores <= float(umbral_inlier)
            numero = int(np.count_nonzero(mascara))
            rmse = (
                float(np.sqrt(np.mean(errores[mascara] ** 2)))
                if numero > 0
                else float("inf")
            )

            if numero > mejor_numero or (
                numero == mejor_numero and rmse < mejor_rmse
            ):
                mejor_numero = numero
                mejor_rmse = rmse
                mejor_mascara = mascara
                mejor_transformacion = propuesta

    if mejor_mascara is None or mejor_numero < 2:
        raise RuntimeError("No se pudo estimar ninguna transformación candidata.")

    refinada = estimar_transformacion_rigida_2d(
        origen[mejor_mascara],
        destino[mejor_mascara],
    )
    errores = calcular_errores_correspondencias(refinada, origen, destino)
    mascara = errores <= float(umbral_inlier)
    numero_inliers = int(np.count_nonzero(mascara))
    fraccion = numero_inliers / len(origen)
    rmse = (
        float(np.sqrt(np.mean(errores[mascara] ** 2)))
        if numero_inliers > 0
        else float("inf")
    )

    aceptado = (
        numero_inliers >= MINIMO_INLIERS
        and fraccion >= MINIMA_FRACCION_INLIERS
        and rmse <= MAXIMO_RMSE_GEOMETRICO
    )

    return {
        "candidate_index": int(indice_candidato),
        "current_index": int(indice_actual),
        "measurement": refinada,
        "errors": errores,
        "inlier_mask": mascara,
        "inliers": numero_inliers,
        "outliers": int(len(origen) - numero_inliers),
        "inlier_ratio": float(fraccion),
        "rmse": rmse,
        "accepted_geometry": bool(aceptado),
        "source_points": origen,
        "target_points": destino,
    }
```

El procedimiento prueba pares de correspondencias.

Cada par genera una transformación candidata.

Después se cuentan los inliers de todo el conjunto.

La mejor hipótesis maximiza:

$$
N_{\mathrm{inliers}}
$$

y, en caso de empate, minimiza el RMSE.

La transformación se refina utilizando todos los inliers.

El candidato se acepta si cumple simultáneamente:

$$
N_{\mathrm{inliers}}
\ge
24
$$

$$
\frac{N_{\mathrm{inliers}}}{N}
\ge
0.55
$$

$$
\operatorname{RMSE}_{\mathrm{geom}}
\le
0.050\ \text{m}
$$

---

#### Evaluación completa de candidatos

```python
def evaluar_candidatos_loop(base_lugares, indice_actual):
    """Combina similitud visual, separación temporal y geometría."""

    candidatos = generar_candidatos_loop(base_lugares, indice_actual)

    # Se garantiza que el alias visual x8 esté presente en la demostración.
    indices = {item["index"] for item in candidatos}
    if INDICE_CANDIDATO_FALSO not in indices:
        entrada = base_lugares[INDICE_CANDIDATO_FALSO]
        candidatos.append(
            {
                "index": INDICE_CANDIDATO_FALSO,
                "name": entrada["name"],
                "similarity": calcular_similitud_lugares(
                    base_lugares[indice_actual]["descriptor"],
                    entrada["descriptor"],
                ),
                "temporal_separation": abs(
                    indice_actual - INDICE_CANDIDATO_FALSO
                ),
                "passes_similarity": True,
            }
        )

    evaluaciones = []
    for candidato in candidatos:
        geometria = verificar_candidato_geometricamente(
            candidato["index"],
            indice_actual,
        )
        evaluacion = dict(candidato)
        evaluacion.update(geometria)
        evaluacion["accepted"] = bool(
            evaluacion["passes_similarity"]
            and evaluacion["temporal_separation"] >= SEPARACION_TEMPORAL_MINIMA
            and evaluacion["accepted_geometry"]
        )
        evaluaciones.append(evaluacion)

    evaluaciones.sort(
        key=lambda item: (
            not item["accepted"],
            -item["similarity"],
            -item["inliers"],
        )
    )

    aceptados = [item for item in evaluaciones if item["accepted"]]
    if len(aceptados) != 1:
        raise ValueError("Debe existir exactamente un cierre verificado.")

    return {
        "candidates": candidatos,
        "evaluations": evaluaciones,
        "accepted": aceptados[0],
        "false_candidate": next(
            item
            for item in evaluaciones
            if item["candidate_index"] == INDICE_CANDIDATO_FALSO
        ),
    }
```

La decisión final combina:

```text
similitud visual

separación temporal

verificación geométrica
```

Un candidato se acepta únicamente si supera las tres pruebas.

Los resultados son:

| Candidato | Similitud | Separación temporal | Inliers | Outliers | Fracción de inliers | RMSE geométrico | Resultado |
|---:|---:|---:|---:|---:|---:|---:|---|
| `x0` | `1.000000000` | `24` | `36` | `8` | `0.818182` | `0.004220624 m` | `aceptado` |
| `x8` | `0.993844783` | `16` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x1` | `0.966024092` | `23` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x2` | `0.916147856` | `22` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x3` | `0.841527583` | `21` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |

El candidato verdadero es:


```text
pose:
x0

similitud:
1.000000000

inliers:
36 de 44

RMSE geométrico:
0.004220624 m
```

El alias perceptual destacado es:


```text
pose:
x8

similitud:
0.993844783

inliers:
3

RMSE geométrico:
0.020569913 m

decisión:
rechazado
```

La comparación demuestra:

```text
similitud alta
no implica
geometría válida
```

---

#### Creación del pose graph sin cierre

```python
def crear_pose_graph_base(trayectoria_real, odometria, estimacion_inicial):
    """Crea un pose graph con prior y odometría, todavía sin loop closure."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    estimacion_inicial = validar_trayectoria(
        estimacion_inicial,
        "estimación inicial",
    )
    if trayectoria_real.shape != estimacion_inicial.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)

    graph = nx.Graph()
    for indice, (pose_real, pose_inicial) in enumerate(
        zip(trayectoria_real, estimacion_inicial)
    ):
        graph.add_node(
            f"x{indice}",
            index=indice,
            node_type="pose",
            dimension=3,
            true_pose=pose_real.copy(),
            initial_estimate=pose_inicial.copy(),
            estimate=pose_inicial.copy(),
            is_prior=indice == 0,
        )

    factor_order = []
    for indice, medicion in enumerate(odometria["measured"], start=1):
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=nombre,
            factor_type="odometry",
            variables=(f"x{indice - 1}", f"x{indice}"),
            measurement=medicion.copy(),
            true_measurement=odometria["ideal"][indice - 1].copy(),
            covariance=cov_odom.copy(),
            information=calcular_matriz_informacion(cov_odom),
            robust_kernel=None,
        )
        factor_order.append(nombre)

    prior = {
        "factor_name": "prior_x0",
        "factor_type": "prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior.copy(),
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    graph.graph.update(
        {
            "prior": prior,
            "variable_order": [f"x{i}" for i in range(len(trayectoria_real))],
            "factor_order": factor_order,
            "state_dimension": 3 * len(trayectoria_real),
            "reference_frame": "x0",
            "has_loop_closure": False,
            "description": "Pose graph con prior y odometría, sin cierre",
        }
    )
    return graph
```

Esta función crea el grafo inicial.

#### Nodos

Cada nodo almacena:

```text
index

node_type = pose

dimension = 3

true_pose

initial_estimate

estimate

is_prior
```

#### Odometría

Se crean veinticuatro aristas:

```text
odom_0_1
odom_1_2
...
odom_23_24
```

Cada factor contiene:

```text
variables

measurement

true_measurement

covariance

information

robust_kernel
```

Las odometrías no utilizan kernel robusto.

#### Prior

El prior fija `x0`.

#### Topología inicial

Antes del loop:

```text
25 nodos

24 aristas binarias

grafo conectado

estructura de árbol

sin cierre de ciclo
```

---

#### Incorporación del loop closure

```python
def añadir_loop_closure(graph, deteccion):
    """Añade al grafo únicamente el candidato verificado."""

    if graph.graph.get("has_loop_closure"):
        raise ValueError("El grafo ya contiene un cierre de ciclo.")

    aceptado = deteccion["accepted"]
    indice_actual = aceptado["current_index"]
    indice_candidato = aceptado["candidate_index"]
    if graph.has_edge(f"x{indice_actual}", f"x{indice_candidato}"):
        raise ValueError("El cierre coincide con una arista ya existente.")

    cov_loop = crear_covarianza_diagonal(SIGMAS_CIERRE)
    nombre = f"loop_{indice_actual}_{indice_candidato}"
    graph.add_edge(
        f"x{indice_actual}",
        f"x{indice_candidato}",
        factor_name=nombre,
        factor_type="loop_closure",
        variables=(f"x{indice_actual}", f"x{indice_candidato}"),
        measurement=aceptado["measurement"].copy(),
        true_measurement=np.zeros(3, dtype=float),
        covariance=cov_loop.copy(),
        information=calcular_matriz_informacion(cov_loop),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER_LOOP},
        similarity=aceptado["similarity"],
        inliers=aceptado["inliers"],
        outliers=aceptado["outliers"],
        geometric_rmse=aceptado["rmse"],
    )
    graph.graph["factor_order"].append(nombre)
    graph.graph["has_loop_closure"] = True
    graph.graph["loop_factor_name"] = nombre
    graph.graph["description"] = "Pose graph con cierre de ciclo verificado"
    return nombre
```

Solo se añade el candidato aceptado.

La arista conecta:

$$
x_{24}
\longleftrightarrow
x_0
$$

El factor almacena:

```text
factor_name

factor_type = loop_closure

variables

measurement

true_measurement

covariance

information

kernel Huber

similitud

inliers

outliers

RMSE geométrico
```

El kernel robusto utiliza:

$$
\delta=15
$$

Después de añadir la arista:

```text
25 nodos

25 aristas binarias

1 ciclo

1 loop closure verificado
```

---

#### Extracción y actualización de estimaciones

```python
def obtener_estimaciones(graph, atributo="estimate"):
    """Extrae las poses en el orden global del estado."""

    return np.asarray(
        [
            validar_pose(graph.nodes[nombre][atributo], nombre)
            for nombre in graph.graph["variable_order"]
        ],
        dtype=float,
    )
```

```python
def actualizar_estimaciones_grafo(graph, poses):
    """Copia una trayectoria al atributo estimate de cada nodo."""

    poses = validar_trayectoria(poses, "poses")
    if len(poses) != len(graph.graph["variable_order"]):
        raise ValueError("El número de poses no coincide con el grafo.")
    for nombre, pose in zip(graph.graph["variable_order"], poses):
        graph.nodes[nombre]["estimate"] = pose.copy()
```

Estas funciones permiten conservar y recuperar:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada
```

---

#### Recuperación de factores

```python
def obtener_factor(graph, factor_name):
    """Recupera un factor por su nombre estable."""

    if factor_name == "prior_x0":
        return dict(graph.graph["prior"])
    for origen, destino, datos in graph.edges(data=True):
        if datos.get("factor_name") == factor_name:
            factor = dict(datos)
            factor["origin"] = origen
            factor["target"] = destino
            return factor
    raise KeyError(f"No existe el factor {factor_name!r}.")
```

El prior se obtiene de los metadatos del grafo.

Las restricciones binarias se recuperan mediante su nombre estable.

---

#### Residuos del grafo

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el error geométrico de un prior."""

    return calcular_movimiento_relativo(medicion, pose)
```

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Predice la medición relativa entre dos poses."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z⁻¹ ⊕ (x_i⁻¹ ⊕ x_j)."""

    prediccion = calcular_prediccion_relativa(pose_origen, pose_destino)
    return calcular_movimiento_relativo(medicion, prediccion)
```

```python
def calcular_residuo_factor(graph, factor_name, poses):
    """Calcula el residuo de un prior, odometría o cierre de ciclo."""

    poses = validar_trayectoria(poses, "poses")
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    factor = obtener_factor(graph, factor_name)

    if factor["factor_type"] == "prior":
        nombre = factor["variables"][0]
        return calcular_residuo_prior(
            poses[indices[nombre]],
            factor["measurement"],
        )

    origen, destino = factor["variables"]
    return calcular_residuo_relativo(
        poses[indices[origen]],
        poses[indices[destino]],
        factor["measurement"],
    )
```

El prior utiliza:

$$
e_0
=
z_0^{-1}\oplus x_0
$$

La predicción relativa es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo de odometría o loop es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

La función general distingue:

```text
prior

odometry

loop_closure
```

---

#### Peso robusto de Huber

```python
def calcular_peso_huber(residuo, informacion, delta=DELTA_HUBER_LOOP):
    """Calcula el peso IRLS asociado a un kernel de Huber."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    if delta <= 0.0 or not np.isfinite(delta):
        raise ValueError("delta debe ser positivo y finito.")

    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta or norma <= 1e-12:
        return 1.0
    return float(delta / norma)
```

Primero se calcula el error de Mahalanobis:

$$
s
=
e^T\Omega e
$$

Si:

$$
\sqrt{s}\le\delta
$$

el peso es:

$$
w=1
$$

Para residuos mayores:

$$
w
=
\frac{\delta}{\sqrt{s}}
$$

El candidato falso tendría un peso hipotético de:


$$
w_{\mathrm{falso}}
=
0.064204211
$$

Esto ilustra cómo un kernel robusto reduce la influencia de un factor extremo.

---

#### Coste robusto de Huber

```python
def calcular_coste_huber(residuo, informacion, delta=DELTA_HUBER_LOOP):
    """Calcula el coste de Huber a partir de la norma de Mahalanobis."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta:
        return 0.5 * norma**2
    return float(delta * (norma - 0.5 * delta))
```

La contribución del factor es:

$$
\rho(s)
=
\begin{cases}
\frac{1}{2}s,
&
\sqrt{s}\le\delta
\\
\delta\sqrt{s}
-
\frac{1}{2}\delta^2,
&
\sqrt{s}>\delta
\end{cases}
$$

---

#### Jacobianos locales numéricos

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    poses,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula bloques jacobianos con diferencias centrales."""

    poses = validar_trayectoria(poses, "poses")
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    bloques = {}

    for nombre in factor["variables"]:
        indice_pose = indices[nombre]
        bloque = np.zeros((3, 3), dtype=float)

        for componente in range(3):
            delta = np.zeros(3, dtype=float)
            delta[componente] = epsilon
            poses_mas = poses.copy()
            poses_menos = poses.copy()
            poses_mas[indice_pose] = aplicar_incremento_local(
                poses[indice_pose], delta
            )
            poses_menos[indice_pose] = aplicar_incremento_local(
                poses[indice_pose], -delta
            )

            residuo_mas = calcular_residuo_factor(
                graph, factor_name, poses_mas
            )
            residuo_menos = calcular_residuo_factor(
                graph, factor_name, poses_menos
            )
            diferencia = residuo_mas - residuo_menos
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

Los bloques se calculan mediante diferencias centrales:

$$
\frac{\partial e}
{\partial\Delta x_{i,k}}
\approx
\frac{
e(x_i\oplus\varepsilon_k)
-
e(x_i\oplus(-\varepsilon_k))
}{
2\varepsilon
}
$$

con:

$$
\varepsilon=10^{-7}
$$

---

#### Ensamblaje del sistema global

```python
def ensamblar_sistema(graph, poses, incluir_prior=True, usar_robustez=True):
    """Ensambla e, J, Omega efectiva, H, g y el coste global."""

    poses = validar_trayectoria(poses, "poses")
    orden_variables = graph.graph["variable_order"]
    factores = list(graph.graph["factor_order"])
    if incluir_prior:
        factores = ["prior_x0"] + factores

    numero_filas = 3 * len(factores)
    numero_columnas = 3 * len(orden_variables)
    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion = np.zeros((numero_filas, numero_filas), dtype=float)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(orden_variables)
    }
    factor_slices = {}
    robust_weights = {}
    cost_by_type = {"prior": 0.0, "odometry": 0.0, "loop_closure": 0.0}

    for indice_factor, factor_name in enumerate(factores):
        filas = slice(3 * indice_factor, 3 * indice_factor + 3)
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, poses)
        residual[filas] = residuo

        peso = 1.0
        kernel = factor.get("robust_kernel")
        if usar_robustez and kernel and kernel.get("type") == "huber":
            peso = calcular_peso_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
            coste_factor = calcular_coste_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
        else:
            coste_factor = 0.5 * float(
                residuo.T @ factor["information"] @ residuo
            )

        informacion[filas, filas] = peso * factor["information"]
        robust_weights[factor_name] = peso
        cost_by_type[factor["factor_type"]] += coste_factor

        bloques = calcular_jacobianos_locales_numericos(
            graph, factor_name, poses
        )
        for variable, bloque in bloques.items():
            columna = 3 * indices[variable]
            jacobiano[filas, columna : columna + 3] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion @ jacobiano
    gradiente = jacobiano.T @ informacion @ residual
    coste = float(sum(cost_by_type.values()))

    return {
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "cost_by_type": cost_by_type,
        "robust_weights": robust_weights,
    }
```

El sistema final tiene:

$$
X\in\mathbb{R}^{75}
$$

porque:

$$
25\cdot3=75
$$

Los factores son:

```text
1 prior

24 odometrías

1 loop closure
```

Por tanto:

$$
e\in\mathbb{R}^{78}
$$

y:

$$
J\in\mathbb{R}^{78\times75}
$$

La función construye:

$$
H=J^T\Omega_{\mathrm{efectiva}}J
$$

$$
g=J^T\Omega_{\mathrm{efectiva}}e
$$

El coste se separa por tipo:

```text
prior

odometry

loop_closure
```

La información efectiva del loop es:

$$
\Omega_{\mathrm{loop}}^{\mathrm{efectiva}}
=
w_{\mathrm{loop}}
\Omega_{\mathrm{loop}}
$$

---

#### Coste total

```python
def calcular_coste_total(graph, poses):
    """Calcula el coste robusto ponderado del pose graph."""

    return float(ensamblar_sistema(graph, poses)["cost"])
```

El coste inicial es:


$$
F_{\mathrm{inicial}}
=
142.091399456591
$$

El coste final es:


$$
F_{\mathrm{final}}
=
0.338214553252
$$

---

#### Aplicación del incremento global

```python
def aplicar_incremento_estado(poses, incremento):
    """Aplica un vector de incrementos locales a todas las poses."""

    poses = validar_trayectoria(poses, "poses")
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3 * len(poses),):
        raise ValueError("La dimensión del incremento no coincide con el estado.")
    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe ser finito.")

    resultado = []
    for indice, pose in enumerate(poses):
        delta = incremento[3 * indice : 3 * indice + 3]
        resultado.append(aplicar_incremento_local(pose, delta))
    return validar_trayectoria(np.asarray(resultado), "poses actualizadas")
```

El vector:

$$
\Delta X
=
\begin{bmatrix}
\Delta x_0\\
\Delta x_1\\
\vdots\\
\Delta x_{24}
\end{bmatrix}
$$

se divide en bloques de tres componentes.

Todas las poses se actualizan, no solo la última.

---

#### Error de cierre

```python
def calcular_error_cierre(graph, poses):
    """Calcula el residuo y las magnitudes del cierre aceptado."""

    factor_name = graph.graph.get("loop_factor_name")
    if factor_name is None:
        pose_final = validar_trayectoria(poses)[-1]
        pose_inicial = validar_trayectoria(poses)[0]
        residuo = calcular_movimiento_relativo(pose_final, pose_inicial)
    else:
        residuo = calcular_residuo_factor(graph, factor_name, poses)

    return {
        "residual": residuo,
        "translation": float(np.linalg.norm(residuo[:2])),
        "orientation_deg": float(np.rad2deg(abs(residuo[2]))),
    }
```

Antes de existir una arista, la función compara directamente la pose final con la inicial.

Después de añadir el factor utiliza su residuo.

La reducción es:


```text
error de cierre inicial:
0.580529676 m

error de cierre final:
0.000419975 m

error angular inicial:
7.920019946°

error angular final:
0.072837686°
```

---

#### Métricas respecto al ground truth

```python
def calcular_metricas_trayectoria(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación respecto al ground truth."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2], axis=1
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2], trayectoria[:, 2]
            )
        ],
        dtype=float,
    )

    return {
        "position_errors": errores_posicion,
        "orientation_errors": errores_angulo,
        "position_rmse": float(np.sqrt(np.mean(errores_posicion**2))),
        "position_mae": float(np.mean(errores_posicion)),
        "position_max": float(np.max(errores_posicion)),
        "orientation_rmse_deg": float(
            np.rad2deg(np.sqrt(np.mean(errores_angulo**2)))
        ),
        "orientation_max_deg": float(
            np.rad2deg(np.max(np.abs(errores_angulo)))
        ),
    }
```

El RMSE de posición es:

$$
\operatorname{RMSE}_p
=
\sqrt{
\frac{1}{N}
\sum_i
\left\|
p_i-p_i^{\mathrm{real}}
\right\|_2^2
}
$$

La comparación es:

| Métrica | Antes del loop | Después de optimizar |
|---|---:|---:|
| RMSE de posición | `0.403562868 m` | `0.096010590 m` |
| MAE de posición | `0.348693616 m` | `0.087405009 m` |
| Error máximo de posición | `0.631875688 m` | `0.138950973 m` |
| RMSE angular | `4.510797919°` | `0.297890121°` |
| Error angular máximo | `7.719125503°` | `0.544296422°` |

#### Evolución de poses seleccionadas

| Pose | Posición real | Posición inicial | Posición optimizada | Error inicial | Error final |
|---:|---|---|---|---:|---:|
| `0` | `(0.0000, 0.0000)` | `(0.0000, 0.0000)` | `(-0.0000, 0.0000)` | `0.000000 m` | `0.000000 m` |
| `4` | `(-1.3473, 3.2571)` | `(-1.4206, 3.2734)` | `(-1.4094, 3.2974)` | `0.075102 m` | `0.074020 m` |
| `8` | `(-7.8527, 3.2571)` | `(-7.9849, 2.9948)` | `(-7.9906, 3.2720)` | `0.293734 m` | `0.138761 m` |
| `12` | `(-9.2000, 0.0000)` | `(-9.0892, -0.3597)` | `(-9.3244, -0.0089)` | `0.376409 m` | `0.124734 m` |
| `16` | `(-7.8527, -3.2571)` | `(-7.4565, -3.5090)` | `(-7.9578, -3.2850)` | `0.469440 m` | `0.108760 m` |
| `20` | `(-1.3473, -3.2571)` | `(-0.8866, -2.8847)` | `(-1.3625, -3.3297)` | `0.592362 m` | `0.074189 m` |
| `24` | `(0.0000, 0.0000)` | `(0.0446, 0.5580)` | `(-0.0108, -0.0189)` | `0.559798 m` | `0.021759 m` |

---

#### Rango y libertad de gauge

```python
def analizar_rango_y_gauge(graph, poses):
    """Compara el rango del jacobiano con y sin prior."""

    con_prior = ensamblar_sistema(graph, poses, incluir_prior=True)["jacobian"]
    sin_prior = ensamblar_sistema(graph, poses, incluir_prior=False)["jacobian"]
    rango_con = int(np.linalg.matrix_rank(con_prior, tol=1e-7))
    rango_sin = int(np.linalg.matrix_rank(sin_prior, tol=1e-7))
    dimension = con_prior.shape[1]
    return {
        "with_prior": {
            "rank": rango_con,
            "nullity": dimension - rango_con,
            "shape": con_prior.shape,
        },
        "without_prior": {
            "rank": rango_sin,
            "nullity": dimension - rango_sin,
            "shape": sin_prior.shape,
        },
    }
```

Sin prior permanecen tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

| Sistema | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(75, 75)` | `72` | `3` |
| Con prior | `(78, 75)` | `75` | `0` |

---

#### Resolución de Levenberg-Marquardt

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)
    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene una dimensión incorrecta.")
    if not np.isfinite(damping) or damping <= 0.0:
        raise ValueError("El damping debe ser positivo y finito.")

    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)
    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]

    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento calculado no es finito.")
    return incremento
```

Se resuelve:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

sin calcular explícitamente la inversa de la Hessiana.

---

#### Optimización robusta

```python
def optimizar_pose_graph(graph, poses_iniciales, max_iteraciones=MAX_ITERACIONES):
    """Optimiza el pose graph con Levenberg-Marquardt y Huber en el loop."""

    poses = validar_trayectoria(poses_iniciales, "poses iniciales")
    damping = LAMBDA_INICIAL
    history = []
    converged = False

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, poses)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(12):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(poses, incremento)
            sistema_candidato = ensamblar_sistema(graph, candidato)
            coste_candidato = sistema_candidato["cost"]

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "poses_before": poses.copy(),
                "poses_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": coste_candidato < coste_antes,
                "loop_weight_before": sistema["robust_weights"].get(
                    graph.graph.get("loop_factor_name"), 1.0
                ),
            }

            if coste_candidato < coste_antes:
                poses = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, poses)
        metricas = calcular_metricas_trayectoria(
            obtener_estimaciones(graph, "true_pose"),
            poses,
        )
        cierre = calcular_error_cierre(graph, poses)
        mejor_intento.update(
            {
                "poses_after": poses.copy(),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "rmse_after": metricas["position_rmse"],
                "closure_after": cierre["translation"],
                "closure_angle_after_deg": cierre["orientation_deg"],
                "loop_weight_after": sistema_despues["robust_weights"].get(
                    graph.graph.get("loop_factor_name"), 1.0
                ),
            }
        )
        history.append(mejor_intento)

        if not aceptado:
            break

        mejora_relativa = (
            coste_antes - sistema_despues["cost"]
        ) / max(coste_antes, 1.0)
        if mejor_intento["step_norm"] < TOLERANCIA_INCREMENTO:
            converged = True
            break
        if mejora_relativa < TOLERANCIA_COSTE_RELATIVO:
            converged = True
            break

    return {
        "initial_poses": validar_trayectoria(poses_iniciales),
        "optimized_poses": poses,
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, poses),
    }
```

Cada iteración:

```text
ensambla el sistema

calcula el peso robusto del loop

resuelve un incremento

crea una trayectoria candidata

evalúa el coste robusto

acepta si el coste disminuye

actualiza el damping

comprueba convergencia
```

La historia es:

| Iteración | Coste antes | Coste después | RMSE | Cierre | Peso del loop | $\lambda$ | Norma del paso | Aceptada |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `1` | `142.091399456591` | `2.429965630581` | `0.158127494 m` | `0.080531020 m` | `1.000000000` | `0.001` | `1.79818526629` | `sí` |
| `2` | `2.429965630581` | `0.342110459980` | `0.099652113 m` | `0.000821290 m` | `1.000000000` | `0.00032` | `0.611613486522` | `sí` |
| `3` | `0.342110459980` | `0.338233873416` | `0.096142342 m` | `0.000436168 m` | `1.000000000` | `0.0001024` | `0.121445989456` | `sí` |
| `4` | `0.338233873416` | `0.338214564248` | `0.096012954 m` | `0.000420330 m` | `1.000000000` | `3.2768e-05` | `0.0091006111535` | `sí` |
| `5` | `0.338214564248` | `0.338214553253` | `0.096010603 m` | `0.000419977 m` | `1.000000000` | `1.048576e-05` | `0.000220754546096` | `sí` |
| `6` | `0.338214553253` | `0.338214553252` | `0.096010590 m` | `0.000419975 m` | `1.000000000` | `3.3554432e-06` | `1.71437543721e-06` | `sí` |

La primera iteración corrige la mayor parte de la deriva.

Las iteraciones siguientes refinan la trayectoria y llevan el peso del cierre verificado hasta uno.

---

#### Construcción del resultado completo

```python
def crear_resultado_loop_closure():
    """Simula detección, verificación, inserción del loop y optimización."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )

    base_lugares = crear_base_lugares(trayectoria_real)
    deteccion = evaluar_candidatos_loop(base_lugares, len(trayectoria_real) - 1)

    graph = crear_pose_graph_base(
        trayectoria_real,
        odometria,
        trayectoria_inicial,
    )
    graph_before_loop = graph.copy()
    graph_before_loop.graph = dict(graph.graph)

    # Antes de insertar el loop, el coste de la cadena es casi cero.
    sistema_sin_loop = ensamblar_sistema(graph, trayectoria_inicial)
    cierre_geometrico_inicial = {
        "residual": calcular_movimiento_relativo(
            trayectoria_inicial[-1], trayectoria_inicial[0]
        )
    }
    cierre_geometrico_inicial["translation"] = float(
        np.linalg.norm(cierre_geometrico_inicial["residual"][:2])
    )
    cierre_geometrico_inicial["orientation_deg"] = float(
        np.rad2deg(abs(cierre_geometrico_inicial["residual"][2]))
    )

    loop_factor_name = añadir_loop_closure(graph, deteccion)
    sistema_inicial = ensamblar_sistema(graph, trayectoria_inicial)
    metricas_iniciales = calcular_metricas_trayectoria(
        trayectoria_real,
        trayectoria_inicial,
    )
    cierre_inicial = calcular_error_cierre(graph, trayectoria_inicial)

    optimizacion = optimizar_pose_graph(graph, trayectoria_inicial)
    trayectoria_optimizada = optimizacion["optimized_poses"]
    actualizar_estimaciones_grafo(graph, trayectoria_optimizada)

    sistema_final = optimizacion["final_system"]
    metricas_finales = calcular_metricas_trayectoria(
        trayectoria_real,
        trayectoria_optimizada,
    )
    cierre_final = calcular_error_cierre(graph, trayectoria_optimizada)
    gauge = analizar_rango_y_gauge(graph, trayectoria_optimizada)

    # Peso que recibiría el candidato falso si se insertara erróneamente.
    falso = deteccion["false_candidate"]
    informacion_loop = calcular_matriz_informacion(
        crear_covarianza_diagonal(SIGMAS_CIERRE)
    )
    residuo_falso = calcular_residuo_relativo(
        trayectoria_inicial[-1],
        trayectoria_inicial[falso["candidate_index"]],
        falso["measurement"],
    )
    falso["hypothetical_robust_weight"] = calcular_peso_huber(
        residuo_falso,
        informacion_loop,
        DELTA_HUBER_LOOP,
    )

    return {
        "graph_before_loop": graph_before_loop,
        "graph": graph,
        "true_trajectory": trayectoria_real,
        "initial_trajectory": trayectoria_inicial,
        "optimized_trajectory": trayectoria_optimizada,
        "odometry": odometria,
        "place_database": base_lugares,
        "detection": deteccion,
        "loop_factor_name": loop_factor_name,
        "system_without_loop": sistema_sin_loop,
        "initial_system": sistema_inicial,
        "final_system": sistema_final,
        "initial_metrics": metricas_iniciales,
        "final_metrics": metricas_finales,
        "geometric_initial_closure": cierre_geometrico_inicial,
        "initial_closure": cierre_inicial,
        "final_closure": cierre_final,
        "optimization": optimizacion,
        "gauge": gauge,
    }
```

Esta función coordina:

```text
trayectoria real

odometría

base de lugares

detección de candidatos

verificación geométrica

pose graph sin loop

incorporación del cierre

sistema inicial

optimización

métricas finales

gauge

peso hipotético del falso candidato
```

---

#### Estados didácticos

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    visible_pose_count=0,
    visible_odometry_count=0,
    show_true=True,
    show_initial=False,
    show_prior=False,
    show_database=False,
    show_candidates=False,
    active_candidate=None,
    show_matches=False,
    show_loop=False,
    show_current=False,
    current_poses=None,
    iteration=None,
    cost=None,
    rmse=None,
    closure_error=None,
    damping=None,
    step_norm=None,
    loop_weight=None,
    accepted=None,
    show_history=False,
    show_connections=False,
):
    """Crea un estado autocontenido para el visualizador."""

    return {
        "phase": str(phase),
        "message": str(message),
        "visible_pose_count": int(visible_pose_count),
        "visible_odometry_count": int(visible_odometry_count),
        "show_true": bool(show_true),
        "show_initial": bool(show_initial),
        "show_prior": bool(show_prior),
        "show_database": bool(show_database),
        "show_candidates": bool(show_candidates),
        "active_candidate": active_candidate,
        "show_matches": bool(show_matches),
        "show_loop": bool(show_loop),
        "show_current": bool(show_current),
        "current_poses": (
            None
            if current_poses is None
            else np.asarray(current_poses, dtype=float).copy()
        ),
        "iteration": None if iteration is None else int(iteration),
        "cost": None if cost is None else float(cost),
        "rmse": None if rmse is None else float(rmse),
        "closure_error": (
            None if closure_error is None else float(closure_error)
        ),
        "damping": None if damping is None else float(damping),
        "step_norm": None if step_norm is None else float(step_norm),
        "loop_weight": None if loop_weight is None else float(loop_weight),
        "accepted": accepted,
        "show_history": bool(show_history),
        "show_connections": bool(show_connections),
    }
```

```python
def interpolar_trayectorias(origen, destino, alpha):
    """Interpola posiciones y orientaciones por el camino angular corto."""

    origen = validar_trayectoria(origen, "origen")
    destino = validar_trayectoria(destino, "destino")
    alpha = float(alpha)
    if origen.shape != destino.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer a [0, 1].")

    resultado = (1.0 - alpha) * origen + alpha * destino
    for indice in range(len(resultado)):
        diferencia = normalizar_angulo(destino[indice, 2] - origen[indice, 2])
        resultado[indice, 2] = normalizar_angulo(
            origen[indice, 2] + alpha * diferencia
        )
    return resultado
```

```python
def crear_estados_animacion(resultado):
    """Crea la secuencia completa de detección y corrección del loop."""

    inicial = resultado["initial_trajectory"]
    optimizada = resultado["optimized_trajectory"]
    numero_poses = len(inicial)
    numero_odometrias = numero_poses - 1
    aceptado = resultado["detection"]["accepted"]
    falso = resultado["detection"]["false_candidate"]
    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Loop closure: reconocer un lugar, verificarlo y añadir una nueva restricción.",
        repeat=3,
        show_true=True,
    )

    for count in range(1, numero_poses + 1):
        add(
            "odometry_build",
            "La odometría construye la trayectoria pose a pose y acumula deriva.",
            visible_pose_count=count,
            visible_odometry_count=max(0, count - 1),
            show_true=True,
            show_initial=True,
            show_prior=True,
        )

    add(
        "drift",
        "El robot ha vuelto físicamente al inicio, pero la odometría no cierra.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        current_poses=inicial,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
    )

    add(
        "database",
        "La observación actual se compara con la base de keyframes anteriores.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
    )

    add(
        "candidates",
        "La similitud visual propone candidatos, pero todavía no crea aristas.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
    )

    add(
        "false_candidate",
        "x8 es visualmente parecido, pero sus correspondencias no son coherentes.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=falso["candidate_index"],
        show_matches=True,
        accepted=False,
    )

    add(
        "true_candidate",
        "x0 supera similitud, separación temporal y verificación geométrica.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_matches=True,
        accepted=True,
    )

    add(
        "loop_added",
        "La transformación verificada se convierte en la arista x24 → x0.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_loop=True,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
        loop_weight=resultado["initial_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
    )

    for entry in resultado["optimization"]["history"]:
        for alpha in (0.0, 0.25, 0.50, 0.75, 1.0):
            poses_interpoladas = interpolar_trayectorias(
                entry["poses_before"],
                entry["poses_after"],
                alpha,
            )
            sistema = ensamblar_sistema(resultado["graph"], poses_interpoladas)
            metricas = calcular_metricas_trayectoria(
                resultado["true_trajectory"],
                poses_interpoladas,
            )
            cierre = calcular_error_cierre(resultado["graph"], poses_interpoladas)
            add(
                "optimization",
                "La optimización redistribuye la inconsistencia por todas las poses.",
                visible_pose_count=numero_poses,
                visible_odometry_count=numero_odometrias,
                show_true=True,
                show_initial=True,
                show_prior=True,
                show_candidates=True,
                active_candidate=aceptado["candidate_index"],
                show_loop=True,
                show_current=True,
                current_poses=poses_interpoladas,
                iteration=entry["iteration"] + 1,
                cost=sistema["cost"],
                rmse=metricas["position_rmse"],
                closure_error=cierre["translation"],
                damping=entry["damping"],
                step_norm=entry["step_norm"],
                loop_weight=sistema["robust_weights"].get(
                    resultado["loop_factor_name"], 1.0
                ),
                accepted=entry["accepted"],
                show_history=True,
            )

    add(
        "robustness",
        "Un kernel robusto limita la influencia de un cierre con residuo extremo.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=falso["candidate_index"],
        show_matches=True,
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=falso["hypothetical_robust_weight"],
        accepted=False,
        show_history=True,
    )

    add(
        "comparison",
        "Antes y después: el cierre reduce deriva, RMSE y error de cierre.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=resultado["final_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
        accepted=True,
        show_history=True,
    )

    add(
        "summary",
        "Reconocimiento propone; geometría verifica; el loop añade coherencia global.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_matches=True,
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=resultado["final_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
        accepted=True,
        show_history=True,
        show_connections=True,
    )

    for step, state in enumerate(states, start=1):
        state["step"] = step
        state["total_steps"] = len(states)

    return states
```

La secuencia contiene:

```text
introducción

construcción de la odometría

deriva final

consulta de la base

aparición de candidatos

rechazo de x8

aceptación de x0

incorporación de la arista x24–x0

seis iteraciones interpoladas

explicación de robustez

comparación final

resumen
```

El número total de estados es:


```text
100
```

Estas funciones preparan los datos de cada paso sin mezclar la lógica matemática del experimento con su representación visual.

---

#### Validación de la detección

```python
def validar_deteccion_loop(resultado):
    """Comprueba recuperación, falso candidato y verificación geométrica."""

    deteccion = resultado["detection"]
    aceptado = deteccion["accepted"]
    falso = deteccion["false_candidate"]

    if aceptado["candidate_index"] != 0:
        raise ValueError("El lugar revisitado correcto debe ser x0.")
    if not aceptado["accepted"]:
        raise ValueError("El candidato verdadero debe aceptarse.")
    if aceptado["similarity"] < UMBRAL_SIMILITUD:
        raise ValueError("El candidato verdadero debe superar la similitud.")
    if aceptado["inliers"] < MINIMO_INLIERS:
        raise ValueError("El candidato verdadero necesita suficientes inliers.")
    if aceptado["rmse"] > MAXIMO_RMSE_GEOMETRICO:
        raise ValueError("El error geométrico del cierre es excesivo.")

    if falso["candidate_index"] != INDICE_CANDIDATO_FALSO:
        raise ValueError("No se ha conservado el candidato falso previsto.")
    if falso["accepted"]:
        raise ValueError("El candidato falso debe rechazarse.")
    if falso["similarity"] < UMBRAL_SIMILITUD:
        raise ValueError("El candidato falso debe ilustrar aliasing visual.")
    if falso["accepted_geometry"]:
        raise ValueError("La geometría debe rechazar el alias visual.")
```

Se comprueba que:

```text
x0 sea el candidato verdadero

x0 supere el umbral visual

x0 tenga suficientes inliers

x0 tenga RMSE geométrico bajo

x8 conserve similitud visual alta

x8 sea rechazado geométricamente
```

---

#### Validación del grafo

```python
def validar_grafo(resultado):
    """Comprueba la topología antes y después del loop closure."""

    antes = resultado["graph_before_loop"]
    despues = resultado["graph"]
    if antes.number_of_nodes() != NUMERO_POSES:
        raise ValueError("Debe existir un nodo por pose.")
    if antes.number_of_edges() != NUMERO_POSES - 1:
        raise ValueError("Antes del loop solo debe existir la cadena odométrica.")
    if not nx.is_tree(antes):
        raise ValueError("Antes del loop el grafo debe ser un árbol.")
    if despues.number_of_edges() != NUMERO_POSES:
        raise ValueError("Después del loop debe existir una arista adicional.")
    if nx.is_tree(despues):
        raise ValueError("Después del loop debe existir un ciclo.")
    if not despues.graph.get("has_loop_closure"):
        raise ValueError("El grafo debe marcar la presencia del cierre.")

    tipos = [datos["factor_type"] for _, _, datos in despues.edges(data=True)]
    if tipos.count("odometry") != NUMERO_POSES - 1:
        raise ValueError("Falta alguna odometría.")
    if tipos.count("loop_closure") != 1:
        raise ValueError("Debe existir exactamente un loop closure.")
```

Antes del loop debe existir un árbol.

Después debe existir exactamente una arista adicional y un ciclo.

También se comprueba que el único cierre conecte `x24` con `x0`.

---

#### Validación del sistema

```python
def validar_sistema(resultado):
    """Valida dimensiones, simetría, ensamblaje y gauge."""

    graph = resultado["graph"]
    poses = resultado["optimized_trajectory"]
    sistema = ensamblar_sistema(graph, poses)
    dimension_estado = 3 * NUMERO_POSES
    dimension_residuo = 3 * (1 + graph.number_of_edges())

    if sistema["jacobian"].shape != (dimension_residuo, dimension_estado):
        raise ValueError("El jacobiano tiene una dimensión incorrecta.")
    if sistema["hessian"].shape != (dimension_estado, dimension_estado):
        raise ValueError("La Hessiana tiene una dimensión incorrecta.")
    if not np.allclose(sistema["hessian"], sistema["hessian"].T, atol=1e-8):
        raise ValueError("La Hessiana debe ser simétrica.")
    if not np.allclose(
        sistema["hessian"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["jacobian"],
        atol=1e-8,
    ):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(
        sistema["gradient"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["residual"],
        atol=1e-8,
    ):
        raise ValueError("g no coincide con JᵀΩe.")

    gauge = resultado["gauge"]
    if gauge["without_prior"]["nullity"] != 3:
        raise ValueError("Sin prior deben quedar tres libertades de gauge.")
    if gauge["with_prior"]["nullity"] != 0:
        raise ValueError("Con prior el sistema debe tener rango completo.")
```

Se validan:

$$
J\in\mathbb{R}^{78\times75}
$$

$$
H\in\mathbb{R}^{75\times75}
$$

$$
H=H^T
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

También se confirma:

```text
sin prior:
nulidad 3

con prior:
nulidad 0
```

---

#### Validación de la optimización

```python
def validar_optimizacion(resultado):
    """Comprueba la mejora tras insertar el loop closure."""

    coste_inicial = resultado["initial_system"]["cost"]
    coste_final = resultado["final_system"]["cost"]
    rmse_inicial = resultado["initial_metrics"]["position_rmse"]
    rmse_final = resultado["final_metrics"]["position_rmse"]
    cierre_inicial = resultado["initial_closure"]["translation"]
    cierre_final = resultado["final_closure"]["translation"]

    if not coste_final < coste_inicial:
        raise ValueError("El coste final debe ser menor.")
    if not rmse_final < rmse_inicial:
        raise ValueError("El RMSE final debe ser menor.")
    if not cierre_final < cierre_inicial:
        raise ValueError("El error de cierre debe reducirse.")
    if cierre_final > 0.20 * cierre_inicial:
        raise ValueError("La mejora del cierre debe ser claramente visible.")

    history = resultado["optimization"]["history"]
    if not history:
        raise ValueError("Debe existir al menos una iteración.")
    accepted_costs = [entry["cost_after"] for entry in history if entry["accepted"]]
    if any(b >= a for a, b in zip(accepted_costs, accepted_costs[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

La solución debe satisfacer:

$$
F_{\mathrm{final}}
<
F_{\mathrm{inicial}}
$$

$$
\operatorname{RMSE}_{\mathrm{final}}
<
\operatorname{RMSE}_{\mathrm{inicial}}
$$

$$
e_{\mathrm{cierre}}^{\mathrm{final}}
<
e_{\mathrm{cierre}}^{\mathrm{inicial}}
$$

Los costes aceptados deben disminuir estrictamente.

---

#### Validación completa

```python
def validar_resultados(resultado, states):
    """Ejecuta todas las validaciones matemáticas y didácticas."""

    validar_deteccion_loop(resultado)
    validar_grafo(resultado)
    validar_sistema(resultado)
    validar_optimizacion(resultado)

    if len(states) < 80:
        raise ValueError("La animación debe contener al menos ochenta estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1]["show_loop"] or not states[-1]["show_current"]:
        raise ValueError("El estado final debe mostrar loop y trayectoria corregida.")
    if not any(state["phase"] == "false_candidate" for state in states):
        raise ValueError("Debe mostrarse el candidato falso rechazado.")

    aceptado = resultado["detection"]["accepted"]
    falso = resultado["detection"]["false_candidate"]
    gauge = resultado["gauge"]
    return {
        "pose_count": resultado["graph"].number_of_nodes(),
        "odometry_count": NUMERO_POSES - 1,
        "loop_count": 1,
        "candidate_count": len(resultado["detection"]["evaluations"]),
        "accepted_candidate": aceptado["candidate_index"],
        "accepted_similarity": aceptado["similarity"],
        "accepted_inliers": aceptado["inliers"],
        "accepted_outliers": aceptado["outliers"],
        "accepted_inlier_ratio": aceptado["inlier_ratio"],
        "accepted_geometric_rmse": aceptado["rmse"],
        "false_candidate": falso["candidate_index"],
        "false_similarity": falso["similarity"],
        "false_inliers": falso["inliers"],
        "false_robust_weight": falso["hypothetical_robust_weight"],
        "state_count": len(states),
        "iterations": resultado["optimization"]["iterations"],
        "converged": resultado["optimization"]["converged"],
        "initial_cost": resultado["initial_system"]["cost"],
        "final_cost": resultado["final_system"]["cost"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "final_rmse": resultado["final_metrics"]["position_rmse"],
        "initial_closure": resultado["initial_closure"]["translation"],
        "final_closure": resultado["final_closure"]["translation"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_metrics"]["orientation_rmse_deg"],
        "initial_loop_weight": resultado["initial_system"]["robust_weights"][resultado["loop_factor_name"]],
        "final_loop_weight": resultado["final_system"]["robust_weights"][resultado["loop_factor_name"]],
        "rank_without_prior": gauge["without_prior"]["rank"],
        "nullity_without_prior": gauge["without_prior"]["nullity"],
        "rank_with_prior": gauge["with_prior"]["rank"],
        "nullity_with_prior": gauge["with_prior"]["nullity"],
        "jacobian_shape": resultado["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_system"]["hessian"].shape,
    }
```

El resumen validado es:

| Magnitud | Resultado |
|---|---:|
| Poses | `25` |
| Odometrías | `24` |
| Loops | `1` |
| Candidatos | `5` |
| Candidato aceptado | `x0` |
| Similitud aceptada | `1.000000000` |
| Inliers aceptados | `36` |
| Outliers aceptados | `8` |
| Fracción de inliers | `0.818181818` |
| RMSE geométrico | `0.004220624 m` |
| Candidato falso | `x8` |
| Similitud falsa | `0.993844783` |
| Inliers falsos | `3` |
| Peso robusto falso | `0.064204211` |
| Estados | `100` |
| Iteraciones | `6` |
| Convergencia | `sí` |
| Coste inicial | `142.091399456591` |
| Coste final | `0.338214553252` |
| RMSE inicial | `0.403562868 m` |
| RMSE final | `0.096010590 m` |
| Cierre inicial | `0.580529676 m` |
| Cierre final | `0.000419975 m` |
| RMSE angular inicial | `4.510797919°` |
| RMSE angular final | `0.297890121°` |
| Peso inicial del loop | `0.883769053` |
| Peso final del loop | `1.000000000` |
| Rango sin prior | `72` |
| Nulidad sin prior | `3` |
| Rango con prior | `75` |
| Nulidad con prior | `0` |
| Forma de J | `(78, 75)` |
| Forma de H | `(75, 75)` |

```text
reducción del coste:
99.761974 %

reducción del RMSE:
76.209261 %

reducción del error de cierre:
99.927657 %
```

La conclusión es:

```text
el reconocimiento visual propone candidatos

la geometría rechaza el alias perceptual

el cierre verificado crea una nueva arista

el kernel robusto protege frente a residuos extremos

la optimización redistribuye la deriva
por todo el pose graph
```

---

### 6.3.46. Resultado visual

![Loop closure: detección, verificación y corrección de la trayectoria](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/03_loop_closure.png)

La figura final resume las tres fases principales.

#### Panel izquierdo: trayectoria con deriva

Muestra:

- trayectoria real cerrada;
- trayectoria odométrica;
- veinticinco poses;
- prior sobre `x0`;
- restricciones consecutivas;
- separación entre la pose final y el origen.

El robot ha regresado físicamente al inicio, pero la odometría termina con:


```text
error de cierre:
0.580530 m

RMSE:
0.403563 m
```

#### Panel central: detección y verificación

Se comparan:

```text
x0:
candidato verdadero

x8:
alias perceptual
```

Ambos presentan una similitud visual alta.

La geometría los diferencia:


```text
x0:
36 inliers
RMSE 0.004221 m
aceptado

x8:
3 inliers
rechazado
```

La arista de cierre se crea únicamente para:

$$
x_{24}
\longleftrightarrow
x_0
$$

#### Panel derecho: trayectoria corregida

Muestra:

- trayectoria inicial atenuada;
- trayectoria optimizada;
- prior;
- arista de loop closure;
- poses corregidas;
- cierre prácticamente satisfecho.

Después de optimizar:


```text
coste:
0.338215

RMSE:
0.096011 m

error de cierre:
0.000420 m
```

La imagen deja claro que la corrección no afecta únicamente a `x24`.

Las poses intermedias se desplazan gradualmente para conservar la coherencia de las odometrías y satisfacer el cierre.

El mensaje visual principal es:

```text
parecido visual
→ candidato

geometría coherente
→ cierre aceptado

nueva arista
→ optimización global
```

---

### 6.3.47. Vídeo o demostración visual

[03_loop_closure.webm](https://github.com/user-attachments/assets/2df02f58-a50d-47cd-a19e-c2c7d27bf244)

El vídeo muestra el proceso completo desde la construcción de la trayectoria hasta la corrección final.

Primero aparece la trayectoria real cerrada.

Después se integran las veinticuatro mediciones de odometría.

La estimación crece pose a pose:

```text
x0
→ x1
→ x2
→ ...
→ x24
```

Durante esta fase se observa la acumulación progresiva de deriva.

Al terminar:

```text
el robot real vuelve al inicio

la odometría no cierra
```

A continuación se presenta la base de lugares anteriores.

La observación actual se compara con los descriptores almacenados.

Aparecen varios candidatos con su:

```text
similitud

separación temporal

identificador
```

El vídeo destaca primero `x8`.

Su similitud es alta:


$$
s(d_{24},d_8)
=
0.993844783
$$

Sin embargo, las correspondencias no admiten una transformación rígida coherente.

Solo aparecen:


```text
3 inliers
```

Por ello, el candidato se rechaza y no se añade ninguna arista.

Después se analiza `x0`.

La similitud es:


$$
s(d_{24},d_0)
=
1.000000000
$$

RANSAC encuentra:


```text
inliers:
36

outliers:
8

fracción de inliers:
0.818182

RMSE geométrico:
0.004221 m
```

El candidato supera:

```text
similitud

separación temporal

verificación geométrica
```

Entonces se incorpora:

$$
\text{loop}_{24,0}
$$

La nueva arista revela la inconsistencia global de la trayectoria.

Comienza la optimización robusta.

En cada iteración se muestran:

```text
coste

RMSE

error de cierre

damping

norma del incremento

peso robusto del loop

aceptación del paso
```

La evolución es:

| Iteración | Coste | RMSE | Cierre | Peso del loop |
|---:|---:|---:|---:|---:|
| `0` | `142.091399457` | `0.403562868 m` | `0.580529676 m` | `0.883769053` |
| `1` | `2.429965631` | `0.158127494 m` | `0.080531020 m` | `1.000000000` |
| `2` | `0.342110460` | `0.099652113 m` | `0.000821290 m` | `1.000000000` |
| `3` | `0.338233873` | `0.096142342 m` | `0.000436168 m` | `1.000000000` |
| `4` | `0.338214564` | `0.096012954 m` | `0.000420330 m` | `1.000000000` |
| `5` | `0.338214553` | `0.096010603 m` | `0.000419977 m` | `1.000000000` |
| `6` | `0.338214553` | `0.096010590 m` | `0.000419975 m` | `1.000000000` |

Los estados interpolados permiten observar que todas las poses se desplazan gradualmente.

La primera iteración elimina la mayor parte de la deriva.

Las restantes refinan el equilibrio entre:

```text
prior

odometría

loop closure
```

Después se explica la robustez.

El falso candidato tendría un peso pequeño:


$$
w_{\mathrm{falso}}
=
0.064204211
$$

Esto no sustituye la verificación geométrica, pero limita el daño de un factor extremo que llegara al optimizador.

El vídeo termina comparando:


```text
coste:
142.091399
→
0.338215

RMSE:
0.403563 m
→
0.096011 m

error de cierre:
0.580530 m
→
0.000420 m
```

El mensaje final es:

```text
el reconocimiento propone

la geometría verifica

el loop closure añade redundancia

la robustez limita outliers

la optimización redistribuye la deriva
```

---

### 6.3.48. Resumen rápido

- Un loop closure conecta dos poses alejadas temporalmente.
- Ambas poses corresponden a un lugar revisitado.
- El cierre físico y el cierre detectado no son lo mismo.
- La odometría acumula deriva.
- La trayectoria puede no cerrar aunque el robot regrese.
- El reconocimiento de lugares genera candidatos.
- Una base de datos almacena keyframes anteriores.
- Los descriptores globales permiten recuperar lugares.
- Los descriptores locales permiten verificar geometría.
- ORB es útil para características visuales binarias.
- Un vocabulario visual resume observaciones.
- La similitud visual no prueba una transformación correcta.
- La asociación de datos establece correspondencias.
- El aliasing perceptual produce lugares ambiguos.
- Un falso positivo introduce una restricción incorrecta.
- Un falso negativo pierde una oportunidad de corrección.
- La consistencia temporal reduce detecciones accidentales.
- La covisibilidad puede reforzar candidatos.
- RANSAC separa inliers y outliers.
- PnP estima una pose a partir de correspondencias 3D-2D.
- La matriz esencial relaciona vistas calibradas.
- ICP puede verificar cierres LiDAR.
- El cierre produce una transformación relativa.
- La medición tiene incertidumbre.
- La información es la inversa de la covarianza.
- El factor depende de dos poses.
- El residuo compara medición y predicción.
- Añadir la arista crea un ciclo.
- El ciclo introduce redundancia.
- La inconsistencia revela deriva.
- La optimización redistribuye el error.
- No se corrige únicamente la última pose.
- Las odometrías limitan cambios bruscos.
- Varios cierres pueden reforzar el mapa.
- Los cierres deben ser mutuamente compatibles.
- Un coste cuadrático es sensible a outliers.
- Los kernels robustos reducen su influencia.
- Huber conserva comportamiento cuadrático cerca de cero.
- Switchable constraints pueden desactivar cierres.
- DCS reduce dinámicamente la información.
- El front-end detecta y verifica.
- El back-end optimiza.
- Los keyframes reducen el número de comparaciones.
- Un cierre puede ejecutarse online.
- El ground truth se utiliza para evaluar.
- La separación temporal mínima evita cierres triviales.
- La transformación debe respetar el sentido de la arista.
- La covarianza debe reflejar la calidad geométrica.
- ORB-SLAM3 es una conexión con reconocimiento y cierre visual.
- Loop closure es una pieza central de Graph SLAM.

---

### 6.3.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Introduce la deriva de odometría |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Explica cómo se optimizan las poses |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta el loop como un factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define el residuo de la nueva arista |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Integra el cierre en el objetivo global |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Define el peso del cierre |
| [5.5. Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | Fija el sistema de referencia |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Redistribuye la inconsistencia |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Muestra los bloques creados por la arista |
| ORB-SLAM3 | Conexión con reconocimiento visual, keyframes y cierres |
| Reconocimiento de lugares | Recupera candidatos anteriores |
| Asociación de datos | Establece correspondencias |
| Verificación geométrica | Decide si el candidato es válido |
| RANSAC | Rechaza correspondencias incompatibles |
| Bag of Visual Words | Recupera imágenes similares |
| Covisibilidad | Refuerza la consistencia local |
| PnP | Estima pose mediante puntos 3D-2D |
| Matriz esencial | Estima geometría entre dos vistas |
| ICP | Alinea nubes de puntos |
| Kernels robustos | Limitan el efecto de cierres falsos |
| Switchable constraints | Permiten desactivar restricciones |
| Dynamic Covariance Scaling | Reduce dinámicamente el peso de outliers |
| Front-end | Detecta y verifica el loop |
| Back-end | Optimiza el grafo con la nueva arista |

---

### 6.3.50. Siguiente lectura recomendada

Después de comprender el cierre de bucle, la continuidad natural es:

```text
observación actual
→ reconocimiento de lugar

candidato
→ verificación geométrica

transformación relativa
→ arista de loop closure

nueva arista
→ optimización global

optimización
→ trayectoria corregida
```

Las siguientes lecturas recomendadas son:

1. **Asociación de datos en SLAM**  
   Para comprender cómo se relacionan observaciones actuales y anteriores.

2. **Reconocimiento de lugares visual**  
   Para estudiar vocabularios visuales, descriptores y recuperación de keyframes.

3. **Verificación geométrica**  
   Para estudiar RANSAC, PnP, matriz esencial e ICP.

4. **Funciones robustas**  
   Para limitar el efecto de cierres incorrectos.

5. **Switchable constraints y DCS**  
   Para tratar outliers dentro de la optimización.

6. **Relocalización**  
   Para recuperar la pose cuando se pierde el seguimiento.

7. **SLAM visual con ORB-SLAM3**  
   Para conectar keyframes, mapa, reconocimiento y optimización.

> **Idea de continuidad:**  
> El loop closure transforma una revisita en una restricción global. El reconocimiento de lugares propone la correspondencia, la verificación geométrica estima y valida la transformación, y la optimización utiliza la nueva arista para redistribuir la deriva acumulada por toda la trayectoria.

---

<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

Un *landmark* es una referencia del entorno que puede observarse desde una o varias poses del robot.

Puede representar:

- una esquina visual;
- un punto característico;
- una baliza;
- una señal;
- una etiqueta AprilTag;
- un reflector LiDAR;
- un árbol;
- una puerta;
- una farola;
- un objeto semántico;
- cualquier elemento suficientemente estable y reconocible.

En un grafo de SLAM, los landmarks pueden aparecer de dos formas principales:

```text
landmark conocido:
su posición ya está fijada

landmark desconocido:
su posición es una variable que debe estimarse
```

Cuando el landmark es conocido, actúa como una referencia absoluta o semiglobal.

Cuando es desconocido, el robot y el landmark se estiman conjuntamente.

```text
pose del robot
      │
      │ observación
      ▼
   landmark
```

Una observación crea una arista entre la pose desde la que se detectó el landmark y la posición del landmark.

$$
x_i
\longleftrightarrow
l_j
$$

El objetivo del SLAM con landmarks es encontrar las poses y, cuando sea necesario, las posiciones de los landmarks que mejor explican todas las observaciones:

$$
X^*,L^*
=
\arg\min_{X,L}
\left[
F_{\mathrm{prior}}
+
F_{\mathrm{odom}}
+
F_{\mathrm{landmarks}}
\right]
$$

donde:

$$
X=
\left\{
x_0,x_1,\ldots,x_N
\right\}
$$

y:

$$
L=
\left\{
l_0,l_1,\ldots,l_M
\right\}
$$

```mermaid
flowchart LR
    O["Odometría"]
    P["Poses del robot"]
    S["Sensor"]
    D["Detección"]
    A["Asociación de datos"]
    L["Landmarks"]
    F["Factores pose-landmark"]
    G["Grafo de SLAM"]
    R["Trayectoria y mapa"]

    O --> P
    P --> S
    S --> D
    D --> A
    A --> L
    P --> F
    L --> F
    F --> G
    G --> R

    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
```

La idea central es:

```text
las poses explican dónde estaba el robot

los landmarks explican qué referencias había en el entorno

las observaciones relacionan ambas cosas

la optimización ajusta trayectoria y mapa conjuntamente
```

---

### 6.4.1. Idea central

Un landmark es un elemento del entorno que puede volver a observarse.

Su utilidad no depende solo de que sea visible.

También debe ser:

- suficientemente estable;
- distinguible;
- localizable;
- asociable entre observaciones;
- útil para restringir la pose.

Un landmark puede ayudar a corregir la trayectoria porque una misma referencia observada desde varias poses introduce redundancia.

---

### 6.4.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir qué es un landmark;
2. distinguir landmark físico y representación matemática;
3. distinguir landmark conocido y desconocido;
4. interpretar un landmark como referencia absoluta;
5. interpretar un landmark como variable;
6. reconocer una arista pose-landmark;
7. construir un grafo bipartito de poses y landmarks;
8. representar landmarks en 2D;
9. representar landmarks en 3D;
10. explicar una observación cartesiana relativa;
11. explicar una observación de rango;
12. explicar una observación de rumbo;
13. explicar una observación rango-rumbo;
14. explicar una observación de píxel;
15. interpretar una función de medición;
16. construir una predicción de observación;
17. definir un residuo pose-landmark;
18. interpretar la covarianza de observación;
19. interpretar la matriz de información;
20. comprender la triangulación;
21. comprender la inicialización de landmarks;
22. comprender la asociación de datos;
23. distinguir correspondencia correcta e incorrecta;
24. reconocer un landmark observado varias veces;
25. comprender la reducción de incertidumbre;
26. interpretar un landmark conocido como prior;
27. interpretar un landmark desconocido como variable;
28. explicar el anclaje mediante referencias conocidas;
29. comprender la libertad de gauge;
30. entender la estructura del jacobiano;
31. reconocer bloques pose-landmark;
32. comprender la estructura dispersa;
33. interpretar la eliminación de landmarks;
34. relacionar el problema con Schur complement;
35. reconocer landmarks visuales;
36. reconocer AprilTags;
37. relacionar OpenCV con detección y pose;
38. reconocer landmarks LiDAR;
39. reconocer landmarks semánticos;
40. comprender mapas semánticos;
41. reconocer landmarks dinámicos;
42. comprender kernels robustos;
43. distinguir front-end y back-end;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura pose-landmark;
47. planificar una animación didáctica;
48. conectar landmarks con Graph SLAM;
49. conectar landmarks con asociación de datos;
50. conectar landmarks con aplicaciones reales.

---

### 6.4.3. Qué es un landmark

Un landmark es una entidad del entorno que puede utilizarse como referencia geométrica.

Matemáticamente puede representarse como:

$$
l_j
$$

En 2D, un landmark puntual puede ser:

$$
l_j=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}
\end{bmatrix}
$$

En 3D:

$$
l_j=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}\\
l_{z_j}
\end{bmatrix}
$$

El landmark no tiene por qué coincidir con un objeto completo.

Puede ser simplemente un punto estable de una superficie.

---

### 6.4.4. Landmark físico y landmark matemático

Un mismo objeto físico puede originar varios landmarks matemáticos.

Ejemplo:

```text
objeto físico:
una ventana

landmarks posibles:
cuatro esquinas
centro
bordes
descriptor semántico
```

También puede ocurrir lo contrario.

Un landmark matemático puede representar una entidad abstracta:

```text
centro de una puerta

eje de una señal

centro de una etiqueta

posición de un árbol
```

---

### 6.4.5. Landmark conocido

Un landmark conocido tiene una posición previamente disponible:

$$
l_j=l_j^{\mathrm{conocido}}
$$

Puede proceder de:

- un mapa previo;
- una calibración;
- topografía;
- GNSS;
- balizas;
- infraestructura instrumentada;
- etiquetas instaladas;
- planos del edificio.

En ese caso, el landmark no necesita optimizarse.

La observación restringe directamente la pose del robot.

---

### 6.4.6. Landmark desconocido

Un landmark desconocido no tiene una posición global inicial fiable.

Se añade como variable:

$$
l_j\in\mathbb{R}^d
$$

La optimización estima simultáneamente:

$$
X
$$

y:

$$
L
$$

Por tanto, el estado completo puede ser:

$$
Y=
\begin{bmatrix}
x_0\\
x_1\\
\vdots\\
x_N\\
l_0\\
l_1\\
\vdots\\
l_M
\end{bmatrix}
$$

---

### 6.4.7. Landmark parcialmente conocido

Algunas referencias no son completamente conocidas.

Ejemplos:

- se conoce una línea, pero no el punto exacto;
- se conoce la altura, pero no la posición horizontal;
- se conoce la identidad, pero no la pose;
- se conoce una región aproximada;
- existe un prior con incertidumbre.

En ese caso se añade un prior débil:

$$
l_j
\approx
\bar l_j
$$

con covarianza:

$$
\Sigma_{l_j}
$$

---

### 6.4.8. Poses y landmarks como nodos

En un grafo de factores aparecen dos tipos de variables:

```text
poses:
x0, x1, ..., xN

landmarks:
l0, l1, ..., lM
```

Una estructura sencilla es:

```text
x0 ─ x1 ─ x2 ─ x3
│    │ ╲  │    │
l0   l1   l2   l3
```

Las aristas horizontales pueden representar odometría.

Las aristas pose-landmark representan observaciones.

---

### 6.4.9. Grafo bipartito de observaciones

Si se ignoran temporalmente las aristas pose-pose, la parte de observaciones forma un grafo bipartito.

Un conjunto contiene poses.

El otro contiene landmarks.

Las aristas solo conectan elementos de conjuntos diferentes:

$$
x_i
\longleftrightarrow
l_j
$$

Esta estructura permite identificar qué poses observan cada landmark.

---

### 6.4.10. Observación de un landmark

Una observación se representa mediante:

$$
z_{ij}
$$

donde:

- $i$ identifica la pose;
- $j$ identifica el landmark.

La medición depende del sensor.

Puede contener:

- posición relativa;
- distancia;
- ángulo;
- rango y rumbo;
- coordenadas de píxel;
- descriptor;
- profundidad;
- orientación relativa;
- clase semántica.

---

### 6.4.11. Función de medición

La predicción de una observación se escribe como:

$$
\hat z_{ij}
=
h(x_i,l_j)
$$

La función:

$$
h
$$

modela cómo debería observarse el landmark desde la pose actual.

El residuo es:

$$
e_{ij}
=
z_{ij}
-
h(x_i,l_j)
$$

Cuando la medición pertenece a una geometría no euclídea, el residuo debe construirse con la operación adecuada.

---

### 6.4.12. Observación cartesiana relativa

En 2D, la posición del landmark en el sistema del robot puede expresarse como:

$$
z_{ij}^{\mathrm{cart}}
=
\begin{bmatrix}
z_x\\
z_y
\end{bmatrix}
$$

La predicción es:

$$
\hat z_{ij}^{\mathrm{cart}}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
$$

donde:

$$
p_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

---

### 6.4.13. Derivación de la predicción cartesiana

La diferencia global es:

$$
d_{ij}
=
l_j-p_i
$$

Para expresarla en el marco local del robot:

$$
\hat z_{ij}
=
R_i^T d_{ij}
$$

con:

$$
R_i=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
$$

La traspuesta transforma del marco global al marco local.

---

### 6.4.14. Observación de rango

Un sensor puede medir únicamente la distancia:

$$
z_{ij}^{r}
=
r_{ij}
$$

La predicción es:

$$
\hat r_{ij}
=
\left\|
l_j-p_i
\right\|_2
$$

El residuo es:

$$
e_{ij}^{r}
=
z_{ij}^{r}
-
\hat r_{ij}
$$

Una sola observación de rango restringe al landmark a una circunferencia en 2D.

---

### 6.4.15. Observación de rumbo

Una observación angular mide la dirección del landmark respecto al robot:

$$
z_{ij}^{\beta}
=
\beta_{ij}
$$

La predicción es:

$$
\hat\beta_{ij}
=
\operatorname{wrap}
\left[
\operatorname{atan2}
\left(
l_{y_j}-p_{y_i},
l_{x_j}-p_{x_i}
\right)
-
\theta_i
\right]
$$

El error angular debe normalizarse.

---

### 6.4.16. Observación rango-rumbo

En 2D es habitual utilizar:

$$
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
$$

La predicción es:

$$
h(x_i,l_j)
=
\begin{bmatrix}
\sqrt{\Delta x^2+\Delta y^2}\\
\operatorname{wrap}
\left[
\operatorname{atan2}(\Delta y,\Delta x)-\theta_i
\right]
\end{bmatrix}
$$

con:

$$
\Delta x=l_{x_j}-p_{x_i}
$$

$$
\Delta y=l_{y_j}-p_{y_i}
$$

---

### 6.4.17. Observación mediante cámara

Una cámara no suele medir directamente la posición 3D completa.

Puede observar coordenadas de píxel:

$$
z_{ij}^{\mathrm{img}}
=
\begin{bmatrix}
u_{ij}\\
v_{ij}
\end{bmatrix}
$$

La predicción se obtiene proyectando el landmark:

$$
\hat z_{ij}^{\mathrm{img}}
=
\pi
\left(
T_{CW_i}l_j
\right)
$$

donde:

$$
\pi
$$

es el modelo de proyección de la cámara.

---

### 6.4.18. Modelo de cámara pinhole

Para un punto en coordenadas de cámara:

$$
P_C=
\begin{bmatrix}
X_C\\
Y_C\\
Z_C
\end{bmatrix}
$$

la proyección ideal es:

$$
u
=
f_x\frac{X_C}{Z_C}+c_x
$$

$$
v
=
f_y\frac{Y_C}{Z_C}+c_y
$$

El residuo visual es la diferencia de reproyección.

---

### 6.4.19. Error de reproyección

Para una observación de píxel:

$$
z_{ij}
$$

y su predicción:

$$
\hat z_{ij}
$$

el residuo es:

$$
e_{ij}^{\mathrm{repr}}
=
z_{ij}-\hat z_{ij}
$$

El coste puede ser:

$$
F_{ij}
=
e_{ij}^{T}
\Omega_{ij}
e_{ij}
$$

Este error es central en *bundle adjustment*.

---

### 6.4.20. Landmark con orientación

Algunos landmarks tienen orientación propia.

Una etiqueta AprilTag puede representarse mediante una pose:

$$
l_j\in SE(3)
$$

En 2D, una baliza orientada podría ser:

$$
l_j=
\begin{bmatrix}
l_x\\
l_y\\
l_\theta
\end{bmatrix}
$$

La observación sería entonces una transformación relativa entre dos poses.

---

### 6.4.21. AprilTags como landmarks

Una etiqueta AprilTag contiene una identidad codificada.

Esto facilita:

- detección;
- identificación;
- asociación de datos;
- estimación de pose;
- reutilización de observaciones.

Si la pose global de la etiqueta es conocida, actúa como referencia.

Si no se conoce, puede añadirse como variable del mapa.

---

### 6.4.22. Landmark visual puntual

Un landmark visual puntual suele estar asociado a:

```text
posición 3D

descriptor

keyframes que lo observan

nivel de escala

ángulo de visión

calidad

estado válido o inválido
```

La posición se estima a partir de varias observaciones.

El descriptor ayuda a reconocer el mismo punto en nuevas imágenes.

---

### 6.4.23. Detección de características

Un detector localiza regiones distintivas de una imagen.

Ejemplos conceptuales:

- esquinas;
- blobs;
- contornos;
- puntos de alta variación;
- regiones repetibles.

El detector decide dónde observar.

El descriptor intenta identificar qué se ha observado.

---

### 6.4.24. Descriptores de características

Cada landmark visual puede asociarse a un descriptor:

$$
d_j
$$

Una observación actual tiene descriptor:

$$
d_{ij}
$$

La asociación puede basarse en una distancia:

$$
D(d_{ij},d_j)
$$

Para descriptores binarios se utiliza habitualmente distancia de Hamming.

---

### 6.4.25. Asociación de datos

La asociación de datos responde:

```text
¿esta observación corresponde
a qué landmark del mapa?
```

Formalmente:

$$
z_{i,k}
\longrightarrow
l_j
$$

Una asociación correcta añade una restricción útil.

Una asociación incorrecta introduce un outlier.

---

### 6.4.26. Landmark nuevo o ya existente

Ante una observación, el sistema debe decidir:

```text
caso A:
corresponde a un landmark conocido

caso B:
crea un landmark nuevo

caso C:
la observación es ambigua

caso D:
la observación se rechaza
```

Esta decisión pertenece principalmente al front-end.

---

### 6.4.27. Triangulación

Un landmark visual 3D puede estimarse a partir de varias observaciones.

Dos rayos ideales deberían intersectar en el punto:

$$
l_j
$$

Con ruido, no se cruzan exactamente.

La triangulación busca una posición compatible con ambas observaciones.

Una línea base pequeña produce alta incertidumbre en profundidad.

---

### 6.4.28. Inicialización de un landmark

La inicialización depende del sensor.

#### Rango-rumbo

Una medición puede transformarse directamente al marco global:

$$
l_j^{(0)}
=
p_i
+
R_i
\begin{bmatrix}
r\cos\beta\\
r\sin\beta
\end{bmatrix}
$$

#### Cámara monocular

Una sola observación no determina la profundidad.

Se necesita:

- otra vista;
- un prior;
- un sensor de profundidad;
- una parametrización inversa.

---

### 6.4.29. Profundidad inversa

Para landmarks visuales lejanos puede utilizarse profundidad inversa:

$$
\rho
=
\frac{1}{d}
$$

Esta parametrización puede ser más estable cuando la profundidad es grande o inicialmente incierta.

El landmark puede describirse mediante:

```text
pose de anclaje

dirección del rayo

profundidad inversa
```

---

### 6.4.30. Landmark observado una vez

Un landmark observado una sola vez aporta poca información.

Puede quedar:

- mal localizado;
- ambiguo;
- condicionado por la pose;
- sensible al ruido;
- no observable en profundidad.

Muchos sistemas exigen varias observaciones antes de considerarlo estable.

---

### 6.4.31. Landmark observado varias veces

Cuando varias poses observan el mismo landmark:

```text
x1 ─ l0

x2 ─ l0

x3 ─ l0
```

se crea redundancia.

El landmark relaciona poses temporalmente diferentes.

Esta estructura puede ayudar a corregir deriva incluso sin una arista pose-pose directa.

---

### 6.4.32. Landmark como cierre indirecto

Supongamos que:

$$
x_i
$$

y:

$$
x_j
$$

observan el mismo landmark:

$$
l_k
$$

Entonces existe el camino:

```text
xi → lk → xj
```

La asociación compartida introduce una relación indirecta entre ambas poses.

Por ello, reconocer landmarks antiguos puede tener un efecto parecido a un cierre de ciclo.

---

### 6.4.33. Landmark conocido como referencia absoluta

Si:

$$
l_j
$$

es conocido globalmente, una observación aporta información absoluta sobre la pose.

Ejemplo:

```text
AprilTag calibrado en una pared

baliza de posición conocida

hito topográfico

señal cartografiada
```

La pose debe situarse de modo que la predicción coincida con la observación.

---

### 6.4.34. Landmark conocido y prior de pose

Un landmark conocido no es exactamente lo mismo que un prior directo sobre la pose.

El prior impone:

$$
x_i\approx\bar x_i
$$

La observación de landmark impone:

$$
h(x_i,l_j^{\mathrm{conocido}})
\approx
z_{ij}
$$

La restricción depende de la geometría y de lo que mida el sensor.

---

### 6.4.35. Landmark desconocido y gauge

Si todas las poses y landmarks son desconocidos y solo existen mediciones relativas, el sistema conserva libertad global.

En 2D puede trasladarse y rotarse todo el conjunto sin cambiar las observaciones.

Por ello se necesita:

- un prior de pose;
- un landmark conocido;
- una referencia externa;
- una convención de anclaje.

---

### 6.4.36. Residuo pose-landmark

Para una observación cartesiana relativa:

$$
e_{ij}
=
z_{ij}
-
R_i^T
\left(
l_j-p_i
\right)
$$

El factor depende de:

```text
pose xi

landmark lj
```

Por tanto, produce dos bloques de jacobiano.

---

### 6.4.37. Jacobiano respecto a la pose

Para:

$$
\hat z_{ij}
=
R_i^T(l_j-p_i)
$$

el jacobiano respecto a la posición de la pose contiene:

$$
-R_i^T
$$

La derivada respecto al ángulo depende de la posición relativa del landmark.

Cuanto más lejos esté el landmark, mayor puede ser el efecto de un pequeño error angular.

---

### 6.4.38. Jacobiano respecto al landmark

Para la misma observación:

$$
\frac{\partial\hat z_{ij}}
{\partial l_j}
=
R_i^T
$$

El factor añade un bloque en las columnas de la pose y otro en las del landmark.

La fila global tiene el patrón:

$$
J_{ij}
=
\begin{bmatrix}
0&\cdots&A_{ij}&\cdots&B_{ij}&\cdots&0
\end{bmatrix}
$$

---

### 6.4.39. Estructura dispersa

Cada observación depende de pocas variables.

Un factor pose-landmark solo afecta a:

```text
una pose

un landmark
```

Por ello, el jacobiano global contiene muchos bloques nulos.

La Hessiana refleja:

- conexiones pose-pose;
- conexiones pose-landmark;
- landmarks compartidos;
- priors.

---

### 6.4.40. Eliminación de landmarks

En problemas visuales puede haber muchas más variables de landmarks que poses.

Una estrategia habitual consiste en eliminar temporalmente los incrementos de landmarks del sistema lineal.

Si el sistema se divide como:

$$
\begin{bmatrix}
H_{pp}&H_{pl}\\
H_{lp}&H_{ll}
\end{bmatrix}
\begin{bmatrix}
\Delta p\\
\Delta l
\end{bmatrix}
=
-
\begin{bmatrix}
g_p\\
g_l
\end{bmatrix}
$$

se puede formar un sistema reducido sobre poses.

---

### 6.4.41. Complemento de Schur

El sistema reducido es:

$$
\left(
H_{pp}
-
H_{pl}H_{ll}^{-1}H_{lp}
\right)
\Delta p
=
-
g_p
+
H_{pl}H_{ll}^{-1}g_l
$$

Después se recuperan los incrementos de landmarks.

Esta técnica es fundamental en muchos problemas de *bundle adjustment*.

---

### 6.4.42. Landmarks semánticos

Un landmark semántico representa una entidad con significado:

- puerta;
- silla;
- coche;
- poste;
- árbol;
- señal;
- edificio;
- habitación.

Puede incluir:

```text
clase

posición

orientación

tamaño

identidad

confianza

estado dinámico
```

Esto permite construir mapas más interpretables.

---

### 6.4.43. Mapas semánticos

Un mapa semántico combina geometría y significado.

Puede responder:

```text
dónde está una puerta

qué objetos hay en una habitación

qué elementos son transitables

qué referencias son permanentes

qué objetos pueden moverse
```

Los factores pueden relacionar poses con objetos completos, planos o regiones.

---

### 6.4.44. Errores comunes

#### Confundir detección con asociación

Detectar una esquina no indica automáticamente qué landmark es.

#### Crear un landmark por cada observación

Se duplican referencias que deberían representar el mismo elemento.

#### Asociar observaciones diferentes al mismo landmark

Se introduce una restricción falsa.

#### No comprobar visibilidad

Un landmark detrás del sensor no debería producir una observación válida.

#### Ignorar el campo de visión

La geometría debe respetar el sensor.

#### No modelar el alcance máximo

Los landmarks demasiado lejanos pueden no ser observables.

#### Tratar una medición angular como euclídea

Los ángulos deben normalizarse.

#### Utilizar una covarianza arbitraria

La confianza debe reflejar el sensor y la geometría.

#### Inicializar mal la profundidad

Una cámara monocular no determina profundidad con una sola vista.

#### Triangular con línea base pequeña

La estimación puede ser muy incierta.

#### No distinguir landmark conocido y variable

La estructura del estado cambia.

#### Optimizar una referencia que debería estar fija

Se pierde el marco global esperado.

#### Fijar como exacto un landmark incierto

Puede deformarse la trayectoria.

#### No anclar el sistema

Aparece libertad de gauge.

#### No eliminar landmarks inestables

Las referencias dinámicas o poco observadas degradan el mapa.

#### Utilizar objetos móviles como referencias estáticas

El modelo deja de ser válido.

#### No aplicar funciones robustas

Una asociación incorrecta puede influir demasiado.

#### No comprobar jacobianos

Un error de signo puede impedir la convergencia.

#### Mezclar marcos de referencia

La medición y la predicción deben expresarse en el mismo marco.

#### No conservar identificadores

La asociación temporal requiere identidades consistentes.

---

### 6.4.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `04_landmarks_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/04_landmarks_slam.py)

El script construye un ejemplo determinista de SLAM 2D con poses y landmarks.

```text
14 poses del robot

6 landmarks

2 landmarks conocidos y fijos

4 landmarks desconocidos y optimizables

13 restricciones de odometría

46 observaciones pose-landmark

1 prior sobre x0
```

La estructura conceptual es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x13
│ ╲   │  ╲       ╲   │
l0  l2  l3  ...   l4  l5
```

Los nodos se dividen en:

```text
poses:
x0, x1, ..., x13

landmarks conocidos:
l0, l1

landmarks desconocidos:
l2, l3, l4, l5
```

Los landmarks conocidos no forman parte del vector de variables porque permanecen fijos.

Los landmarks desconocidos sí se estiman conjuntamente con las poses.

La dimensión del estado es:

$$
14\cdot3+4\cdot2=50
$$

El programa calcula:

```text
trayectoria real

odometría con deriva

campo de visión y alcance

observaciones cartesianas locales

inicialización de landmarks desconocidos

grafo pose-landmark

residuos de prior, odometría y observaciones

jacobianos locales

jacobiano global J

matriz de información efectiva

Hessiana H

gradiente g

kernel robusto de Huber

complemento de Schur

rango y libertad de gauge

optimización con Levenberg-Marquardt

métricas antes y después
```

Los parámetros del experimento son:

```python
LANDMARKS_DESCONOCIDOS = ("l2", "l3", "l4", "l5")
CAMPO_VISION_GRADOS = 250.0
ALCANCE_MINIMO = 0.35
ALCANCE_MAXIMO = 5.8

EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 40
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER_OBSERVACION = 6.0

SIGMAS_PRIOR_POSE = np.array(
    [0.020, 0.020, np.deg2rad(0.45)], dtype=float
)
SIGMAS_ODOMETRIA = np.array(
    [0.085, 0.075, np.deg2rad(1.8)], dtype=float
)
SIGMAS_OBSERVACION = np.array([0.075, 0.075], dtype=float)

SESGO_ESCALA = 1.012
SESGO_LATERAL = 0.008
SESGO_ANGULAR_GRADOS = 0.24


```

No se emplean números aleatorios. La trayectoria, los errores de odometría, las observaciones y las iteraciones son reproducibles.

---

#### Modelo matemático de observación

La posición de un landmark en el sistema local de la pose es:

$$
\hat z_{ij}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
$$

La medición utilizada por el factor es:

$$
z_{ij}
=
\hat z_{ij}
+
n_{ij}
$$

El residuo cartesiano es:

$$
e_{ij}
=
\hat z_{ij}
-
z_{ij}
$$

Cada factor de observación depende de:

```text
una pose xi

un landmark lj
```

Cuando el landmark es conocido, solo la pose aporta columnas al jacobiano.

Cuando el landmark es desconocido, el factor aporta un bloque de pose y otro de landmark.

---

### 6.4.45.1. Validación y geometría básica

Estas funciones fijan las convenciones geométricas utilizadas en todo el ejemplo.

Las poses pertenecen a:

$$
SE(2)
$$

Los landmarks son puntos euclídeos:

$$
l_j\in\mathbb{R}^2
$$

#### Normalizar angulo

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validar pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validar landmark

Valida un landmark puntual 2D.

```python
def validar_landmark(landmark, nombre="landmark"):
    """Valida un landmark puntual 2D."""

    landmark = np.asarray(landmark, dtype=float)
    if landmark.shape != (2,):
        raise ValueError(f"{nombre} debe contener dos componentes.")
    if not np.all(np.isfinite(landmark)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    return landmark.copy()
```

#### Validar trayectoria

Valida una colección de poses con forma (N, 3).

```python
def validar_trayectoria(trayectoria, nombre="trayectoria"):
    """Valida una colección de poses con forma (N, 3)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if len(trayectoria) < 2:
        raise ValueError(f"{nombre} debe contener al menos dos poses.")
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = trayectoria.copy()
    resultado[:, 2] = np.array(
        [normalizar_angulo(valor) for valor in resultado[:, 2]],
        dtype=float,
    )
    return resultado
```

#### Validar landmarks

Valida un diccionario nombre -> posición 2D.

```python
def validar_landmarks(landmarks, nombre="landmarks"):
    """Valida un diccionario nombre -> posición 2D."""

    if not isinstance(landmarks, dict) or not landmarks:
        raise ValueError(f"{nombre} debe ser un diccionario no vacío.")
    return {
        str(clave): validar_landmark(valor, f"{nombre}[{clave!r}]")
        for clave, valor in landmarks.items()
    }
```

#### Conversión de pose a matriz de SE(2)

Convierte una pose 2D en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

#### Conversión de matriz de SE(2) a pose

Convierte una matriz homogénea de SE(2) en una pose.

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

#### Composición de poses en SE(2)

Calcula pose_a ⊕ pose_b.

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

#### Inversión de una pose

Calcula la transformación inversa de una pose.

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

#### Movimiento relativo entre poses

Calcula pose_origen⁻¹ ⊕ pose_destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

#### Aplicar incremento pose

Aplica una perturbación local por la derecha a una pose.

```python
def aplicar_incremento_pose(pose, incremento):
    """Aplica una perturbación local por la derecha a una pose."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento de pose"),
    )
```

#### Aplicar incremento landmark

Aplica un incremento euclídeo a un landmark 2D.

```python
def aplicar_incremento_landmark(landmark, incremento):
    """Aplica un incremento euclídeo a un landmark 2D."""

    landmark = validar_landmark(landmark)
    incremento = validar_landmark(incremento, "incremento de landmark")
    return validar_landmark(landmark + incremento)
```

#### Matriz de rotación 2D

Devuelve una matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Devuelve una matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Crear covarianza diagonal

Crea una covarianza diagonal desde desviaciones estándar.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una covarianza diagonal desde desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.ndim != 1 or len(sigmas) == 0:
        raise ValueError("Los sigmas deben formar un vector no vacío.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Calcular matriz informacion

Valida e invierte una matriz de covarianza.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una matriz de covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.ndim != 2 or covarianza.shape[0] != covarianza.shape[1]:
        raise ValueError("La covarianza debe ser cuadrada.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

### 6.4.45.2. Trayectoria, odometría y landmarks

Este bloque crea el escenario, simula la deriva y genera observaciones solo cuando el landmark está dentro del alcance y del campo de visión.

La trayectoria real es abierta y suave:

$$
x(t)=-4.4+8.8t
$$

$$
y(t)=0.95\sin(2\pi t)+0.28\sin(4\pi t)
$$

El campo de visión es:

$$
250^\circ
$$

y el alcance válido es:

$$
0.35\ \text{m}
\le r
\le
5.8\ \text{m}
$$

#### Crear trayectoria real

Crea una trayectoria suave y abierta para el robot.

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria suave y abierta para el robot."""

    numero_poses = int(numero_poses)
    if numero_poses < 10:
        raise ValueError("Se requieren al menos diez poses.")

    t = np.linspace(0.0, 1.0, numero_poses, dtype=float)
    x = -4.4 + 8.8 * t
    y = 0.95 * np.sin(2.0 * np.pi * t) + 0.28 * np.sin(4.0 * np.pi * t)

    dx = np.gradient(x)
    dy = np.gradient(y)
    theta = np.arctan2(dy, dx)

    return validar_trayectoria(
        np.column_stack((x, y, theta)),
        "trayectoria real",
    )
```

#### Crear mediciones odometria

Genera odometría determinista con deriva moderada.

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva moderada."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.003 * np.sin(0.41 * indice)
        error_longitudinal = 0.005 * np.cos(0.33 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.57 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + 0.09 * np.sin(0.37 * indice)
            + 0.04 * np.cos(0.23 * indice)
        )

        medida = validar_pose(
            np.array(
                [
                    ideal[0] * escala + error_longitudinal,
                    ideal[1] + error_lateral,
                    ideal[2] + error_angular,
                ],
                dtype=float,
            ),
            f"odometría {indice - 1}-{indice}",
        )
        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": np.asarray(ideales, dtype=float),
        "measured": np.asarray(medidas, dtype=float),
    }
```

#### Integrar odometria

Integra una secuencia de mediciones relativas.

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de mediciones relativas."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")

    poses = [pose_inicial.copy()]
    for medicion in mediciones:
        poses.append(componer_poses_se2(poses[-1], medicion))
    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

#### Crear landmarks reales

Crea dos referencias conocidas y cuatro landmarks desconocidos.

```python
def crear_landmarks_reales():
    """Crea dos referencias conocidas y cuatro landmarks desconocidos."""

    return validar_landmarks(
        {
            "l0": np.array([-3.25, 2.15], dtype=float),
            "l1": np.array([3.05, -2.05], dtype=float),
            "l2": np.array([-3.55, -1.75], dtype=float),
            "l3": np.array([-0.85, 2.35], dtype=float),
            "l4": np.array([1.35, -2.20], dtype=float),
            "l5": np.array([3.75, 1.95], dtype=float),
        },
        "landmarks reales",
    )
```

#### Predecir observacion cartesiana

Predice la posición local 2D de un landmark desde una pose.

```python
def predecir_observacion_cartesiana(pose, landmark):
    """Predice la posición local 2D de un landmark desde una pose."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    return rotacion_2d(pose[2]).T @ (landmark - pose[:2])
```

#### Calcular rango rumbo

Calcula rango y rumbo de un landmark respecto a una pose.

```python
def calcular_rango_rumbo(pose, landmark):
    """Calcula rango y rumbo de un landmark respecto a una pose."""

    local = predecir_observacion_cartesiana(pose, landmark)
    rango = float(np.linalg.norm(local))
    rumbo = normalizar_angulo(np.arctan2(local[1], local[0]))
    return rango, rumbo
```

#### Landmark visible

Comprueba alcance y campo de visión para una observación.

```python
def landmark_visible(
    pose,
    landmark,
    campo_vision_grados=CAMPO_VISION_GRADOS,
    alcance_minimo=ALCANCE_MINIMO,
    alcance_maximo=ALCANCE_MAXIMO,
):
    """Comprueba alcance y campo de visión para una observación."""

    rango, rumbo = calcular_rango_rumbo(pose, landmark)
    semiangulo = np.deg2rad(float(campo_vision_grados)) / 2.0
    visible = (
        float(alcance_minimo) <= rango <= float(alcance_maximo)
        and abs(rumbo) <= semiangulo
    )
    return {
        "visible": bool(visible),
        "range": rango,
        "bearing": rumbo,
        "bearing_deg": float(np.rad2deg(rumbo)),
    }
```

#### Crear observaciones landmarks

Genera observaciones cartesianas locales deterministas.

```python
def crear_observaciones_landmarks(trayectoria_real, landmarks_reales):
    """Genera observaciones cartesianas locales deterministas."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    landmarks_reales = validar_landmarks(landmarks_reales, "landmarks reales")
    covarianza = crear_covarianza_diagonal(SIGMAS_OBSERVACION)
    informacion = calcular_matriz_informacion(covarianza)

    observaciones = []
    for indice_pose, pose in enumerate(trayectoria_real):
        for nombre_landmark, landmark in landmarks_reales.items():
            visibilidad = landmark_visible(pose, landmark)
            if not visibilidad["visible"]:
                continue

            ideal = predecir_observacion_cartesiana(pose, landmark)
            indice_landmark = int(nombre_landmark[1:])
            ruido = np.array(
                [
                    0.018 * np.sin(0.47 * (indice_pose + 1) * (indice_landmark + 1))
                    + 0.006 * np.cos(0.19 * (indice_pose + 2)),
                    0.016 * np.cos(0.39 * (indice_pose + 1) * (indice_landmark + 2))
                    - 0.005 * np.sin(0.23 * (indice_pose + 1)),
                ],
                dtype=float,
            )
            medida = validar_landmark(
                ideal + ruido,
                f"observación x{indice_pose}-{nombre_landmark}",
            )

            observaciones.append(
                {
                    "factor_name": f"obs_{indice_pose}_{nombre_landmark}",
                    "factor_type": "landmark_observation",
                    "pose_name": f"x{indice_pose}",
                    "landmark_name": nombre_landmark,
                    "variables": (f"x{indice_pose}", nombre_landmark),
                    "measurement": medida,
                    "true_measurement": ideal,
                    "covariance": covarianza.copy(),
                    "information": informacion.copy(),
                    "range": visibilidad["range"],
                    "bearing": visibilidad["bearing"],
                    "robust_kernel": {
                        "type": "huber",
                        "delta": DELTA_HUBER_OBSERVACION,
                    },
                }
            )

    observaciones.sort(
        key=lambda item: (
            int(item["pose_name"][1:]),
            int(item["landmark_name"][1:]),
        )
    )
    return observaciones
```

#### Contar observaciones por landmark

Cuenta cuántas poses observan cada landmark.

```python
def contar_observaciones_por_landmark(observaciones):
    """Cuenta cuántas poses observan cada landmark."""

    conteo = {}
    for observacion in observaciones:
        nombre = observacion["landmark_name"]
        conteo[nombre] = conteo.get(nombre, 0) + 1
    return conteo
```

#### Inicializar landmark desde observaciones

Inicializa un landmark promediando observaciones transformadas al mundo.

```python
def inicializar_landmark_desde_observaciones(
    nombre_landmark,
    observaciones,
    trayectoria_inicial,
):
    """Inicializa un landmark promediando observaciones transformadas al mundo."""

    trayectoria_inicial = validar_trayectoria(
        trayectoria_inicial,
        "trayectoria inicial",
    )
    candidatas = []
    for observacion in observaciones:
        if observacion["landmark_name"] != nombre_landmark:
            continue
        indice_pose = int(observacion["pose_name"][1:])
        pose = trayectoria_inicial[indice_pose]
        global_estimada = (
            pose[:2]
            + rotacion_2d(pose[2]) @ observacion["measurement"]
        )
        candidatas.append(global_estimada)

    if len(candidatas) < 2:
        raise ValueError(
            f"{nombre_landmark} necesita al menos dos observaciones para inicializarse."
        )

    estimacion = np.mean(np.asarray(candidatas, dtype=float), axis=0)
    indice = int(nombre_landmark[1:])
    sesgo = np.array(
        [
            0.18 * np.sin(0.73 * (indice + 1)),
            -0.16 * np.cos(0.51 * (indice + 1)),
        ],
        dtype=float,
    )
    return validar_landmark(estimacion + sesgo, f"inicial {nombre_landmark}")
```

#### Crear estimaciones iniciales landmarks

Mantiene fijos los conocidos e inicializa los desconocidos.

```python
def crear_estimaciones_iniciales_landmarks(
    landmarks_reales,
    observaciones,
    trayectoria_inicial,
):
    """Mantiene fijos los conocidos e inicializa los desconocidos."""

    landmarks_reales = validar_landmarks(landmarks_reales)
    resultado = {}
    for nombre, posicion in landmarks_reales.items():
        if nombre in LANDMARKS_CONOCIDOS:
            resultado[nombre] = posicion.copy()
        else:
            resultado[nombre] = inicializar_landmark_desde_observaciones(
                nombre,
                observaciones,
                trayectoria_inicial,
            )
    return validar_landmarks(resultado, "landmarks iniciales")
```

### 6.4.45.3. Construcción y gestión del grafo

El grafo contiene veinte nodos:

```text
14 poses

6 landmarks
```

Las aristas binarias son:

```text
13 odometrías

46 observaciones
```

El prior se almacena como un factor unario sobre `x0`.

Los landmarks `l0` y `l1` están marcados como fijos. Los demás forman parte de `variable_order`.

#### Creación del grafo pose-landmark

Construye un grafo con poses, landmarks, odometría y observaciones.

```python
def crear_pose_landmark_graph(
    trayectoria_real,
    trayectoria_inicial,
    landmarks_reales,
    landmarks_iniciales,
    odometria,
    observaciones,
):
    """Construye un grafo con poses, landmarks, odometría y observaciones."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria_inicial = validar_trayectoria(
        trayectoria_inicial,
        "trayectoria inicial",
    )
    landmarks_reales = validar_landmarks(landmarks_reales, "landmarks reales")
    landmarks_iniciales = validar_landmarks(
        landmarks_iniciales,
        "landmarks iniciales",
    )
    if trayectoria_real.shape != trayectoria_inicial.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if set(landmarks_reales) != set(landmarks_iniciales):
        raise ValueError("Los diccionarios de landmarks deben coincidir.")

    graph = nx.Graph()

    for indice, (pose_real, pose_inicial) in enumerate(
        zip(trayectoria_real, trayectoria_inicial)
    ):
        graph.add_node(
            f"x{indice}",
            index=indice,
            node_type="pose",
            dimension=3,
            fixed=False,
            true_pose=pose_real.copy(),
            initial_estimate=pose_inicial.copy(),
            estimate=pose_inicial.copy(),
            is_prior=indice == 0,
        )

    for nombre, posicion_real in landmarks_reales.items():
        fijo = nombre in LANDMARKS_CONOCIDOS
        graph.add_node(
            nombre,
            index=int(nombre[1:]),
            node_type="landmark",
            dimension=2,
            fixed=fijo,
            landmark_kind="known" if fijo else "unknown",
            true_position=posicion_real.copy(),
            initial_estimate=landmarks_iniciales[nombre].copy(),
            estimate=landmarks_iniciales[nombre].copy(),
            observation_count=0,
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR_POSE)
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)

    prior = {
        "factor_name": "prior_x0",
        "factor_type": "pose_prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior.copy(),
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    factor_order = []
    for indice, medicion in enumerate(odometria["measured"], start=1):
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=nombre,
            factor_type="odometry",
            variables=(f"x{indice - 1}", f"x{indice}"),
            measurement=medicion.copy(),
            true_measurement=odometria["ideal"][indice - 1].copy(),
            covariance=cov_odom.copy(),
            information=calcular_matriz_informacion(cov_odom),
            robust_kernel=None,
        )
        factor_order.append(nombre)

    observation_order = []
    for observacion in observaciones:
        datos = dict(observacion)
        nombre = datos.pop("factor_name")
        pose_name = datos["pose_name"]
        landmark_name = datos["landmark_name"]
        graph.add_edge(
            pose_name,
            landmark_name,
            factor_name=nombre,
            **datos,
        )
        graph.nodes[landmark_name]["observation_count"] += 1
        factor_order.append(nombre)
        observation_order.append(nombre)

    variable_order = [f"x{i}" for i in range(len(trayectoria_real))]
    variable_order.extend(LANDMARKS_DESCONOCIDOS)

    variable_slices = {}
    cursor = 0
    for nombre in variable_order:
        dimension = int(graph.nodes[nombre]["dimension"])
        variable_slices[nombre] = slice(cursor, cursor + dimension)
        cursor += dimension

    graph.graph.update(
        {
            "prior": prior,
            "variable_order": variable_order,
            "variable_slices": variable_slices,
            "factor_order": factor_order,
            "observation_order": observation_order,
            "state_dimension": cursor,
            "pose_dimension": 3 * len(trayectoria_real),
            "known_landmarks": list(LANDMARKS_CONOCIDOS),
            "unknown_landmarks": list(LANDMARKS_DESCONOCIDOS),
            "reference_frame": "x0",
            "description": "Grafo SLAM 2D con poses y landmarks",
        }
    )
    return graph
```

#### Obtener factor

Recupera un factor por su nombre estable.

```python
def obtener_factor(graph, factor_name):
    """Recupera un factor por su nombre estable."""

    if factor_name == "prior_x0":
        return dict(graph.graph["prior"])

    for _, _, data in graph.edges(data=True):
        if data.get("factor_name") == factor_name:
            return dict(data)
    raise KeyError(f"No existe el factor {factor_name!r}.")
```

#### Obtener estado

Extrae poses y landmarks del grafo.

```python
def obtener_estado(graph, atributo_pose="estimate", atributo_landmark="estimate"):
    """Extrae poses y landmarks del grafo."""

    poses = np.asarray(
        [
            validar_pose(graph.nodes[f"x{i}"][atributo_pose], f"x{i}")
            for i in range(NUMERO_POSES)
        ],
        dtype=float,
    )
    landmarks = {
        nombre: validar_landmark(graph.nodes[nombre][atributo_landmark], nombre)
        for nombre in sorted(
            [n for n, d in graph.nodes(data=True) if d["node_type"] == "landmark"],
            key=lambda item: int(item[1:]),
        )
    }
    return {"poses": poses, "landmarks": landmarks}
```

#### Copiar estado

Crea una copia profunda y validada del estado geométrico.

```python
def copiar_estado(estado):
    """Crea una copia profunda y validada del estado geométrico."""

    return {
        "poses": validar_trayectoria(estado["poses"], "poses del estado"),
        "landmarks": validar_landmarks(
            estado["landmarks"],
            "landmarks del estado",
        ),
    }
```

#### Actualizar estimaciones grafo

Copia un estado optimizado a los atributos estimate del grafo.

```python
def actualizar_estimaciones_grafo(graph, estado):
    """Copia un estado optimizado a los atributos estimate del grafo."""

    estado = copiar_estado(estado)
    for indice, pose in enumerate(estado["poses"]):
        graph.nodes[f"x{indice}"]["estimate"] = pose.copy()
    for nombre, landmark in estado["landmarks"].items():
        if graph.nodes[nombre]["fixed"]:
            if not np.allclose(
                landmark,
                graph.nodes[nombre]["true_position"],
                atol=1e-12,
            ):
                raise ValueError("Un landmark conocido no puede desplazarse.")
        graph.nodes[nombre]["estimate"] = landmark.copy()
```

### 6.4.45.4. Residuos, robustez y jacobianos

El sistema global se construye a partir de los residuos de todos los factores.

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

Las observaciones utilizan Huber para limitar la influencia de residuos extremos.

Los jacobianos se calculan mediante diferencias centrales con:

$$
\varepsilon=10^{-7}
$$

#### Calcular residuo prior pose

Calcula el residuo de un prior de pose.

```python
def calcular_residuo_prior_pose(medicion, pose):
    """Calcula el residuo de un prior de pose."""

    return calcular_movimiento_relativo(
        validar_pose(medicion, "medición prior"),
        validar_pose(pose, "pose prior"),
    )
```

#### Calcular prediccion odometria

Predice una medición odométrica relativa.

```python
def calcular_prediccion_odometria(pose_origen, pose_destino):
    """Predice una medición odométrica relativa."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

#### Calcular residuo odometria

Compara una odometría medida con su predicción.

```python
def calcular_residuo_odometria(medicion, pose_origen, pose_destino):
    """Compara una odometría medida con su predicción."""

    prediccion = calcular_prediccion_odometria(pose_origen, pose_destino)
    return calcular_movimiento_relativo(
        validar_pose(medicion, "medición odométrica"),
        prediccion,
    )
```

#### Calcular residuo observacion

Calcula el error cartesiano local pose-landmark.

```python
def calcular_residuo_observacion(medicion, pose, landmark):
    """Calcula el error cartesiano local pose-landmark."""

    medicion = validar_landmark(medicion, "medición de landmark")
    prediccion = predecir_observacion_cartesiana(pose, landmark)
    return validar_landmark(
        prediccion - medicion,
        "residuo pose-landmark",
    )
```

#### Calcular residuo factor

Calcula el residuo de prior, odometría u observación.

```python
def calcular_residuo_factor(graph, factor_name, estado):
    """Calcula el residuo de prior, odometría u observación."""

    estado = copiar_estado(estado)
    factor = obtener_factor(graph, factor_name)
    tipo = factor["factor_type"]

    if tipo == "pose_prior":
        indice = int(factor["variables"][0][1:])
        return calcular_residuo_prior_pose(
            factor["measurement"],
            estado["poses"][indice],
        )

    if tipo == "odometry":
        origen, destino = factor["variables"]
        return calcular_residuo_odometria(
            factor["measurement"],
            estado["poses"][int(origen[1:])],
            estado["poses"][int(destino[1:])],
        )

    if tipo == "landmark_observation":
        pose_name, landmark_name = factor["variables"]
        return calcular_residuo_observacion(
            factor["measurement"],
            estado["poses"][int(pose_name[1:])],
            estado["landmarks"][landmark_name],
        )

    raise ValueError(f"Tipo de factor desconocido: {tipo!r}")
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber desde una norma de Mahalanobis.

```python
def calcular_peso_huber(residuo, informacion, delta):
    """Calcula el peso IRLS de Huber desde una norma de Mahalanobis."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta or norma <= 1e-12:
        return 1.0
    return float(delta / norma)
```

#### Coste robusto de Huber

Calcula el coste de Huber asociado a un factor.

```python
def calcular_coste_huber(residuo, informacion, delta):
    """Calcula el coste de Huber asociado a un factor."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta:
        return 0.5 * norma**2
    return float(delta * (norma - 0.5 * delta))
```

#### Aplicar perturbacion variable

Perturba una pose o landmark variable dentro de una copia del estado.

```python
def aplicar_perturbacion_variable(graph, estado, nombre_variable, incremento):
    """Perturba una pose o landmark variable dentro de una copia del estado."""

    resultado = copiar_estado(estado)
    datos = graph.nodes[nombre_variable]
    if datos["node_type"] == "pose":
        indice = int(nombre_variable[1:])
        resultado["poses"][indice] = aplicar_incremento_pose(
            resultado["poses"][indice],
            incremento,
        )
    elif datos["node_type"] == "landmark":
        if datos["fixed"]:
            raise ValueError("No se puede perturbar un landmark conocido.")
        resultado["landmarks"][nombre_variable] = aplicar_incremento_landmark(
            resultado["landmarks"][nombre_variable],
            incremento,
        )
    else:
        raise ValueError("Tipo de variable desconocido.")
    return resultado
```

#### Calcular jacobianos locales numericos

Calcula los bloques jacobianos mediante diferencias centrales.

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    estado,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula los bloques jacobianos mediante diferencias centrales."""

    estado = copiar_estado(estado)
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    dimension_residuo = len(calcular_residuo_factor(graph, factor_name, estado))
    bloques = {}

    for nombre in factor["variables"]:
        datos = graph.nodes[nombre]
        if datos.get("fixed", False):
            continue
        dimension = int(datos["dimension"])
        bloque = np.zeros((dimension_residuo, dimension), dtype=float)

        for componente in range(dimension):
            delta = np.zeros(dimension, dtype=float)
            delta[componente] = epsilon
            estado_mas = aplicar_perturbacion_variable(
                graph,
                estado,
                nombre,
                delta,
            )
            estado_menos = aplicar_perturbacion_variable(
                graph,
                estado,
                nombre,
                -delta,
            )
            residuo_mas = calcular_residuo_factor(
                graph,
                factor_name,
                estado_mas,
            )
            residuo_menos = calcular_residuo_factor(
                graph,
                factor_name,
                estado_menos,
            )
            diferencia = residuo_mas - residuo_menos
            if dimension_residuo == 3:
                diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

#### Seleccionar factores

Selecciona factores para estudiar anclaje y libertad de gauge.

```python
def seleccionar_factores(
    graph,
    incluir_prior=True,
    incluir_observaciones_conocidas=True,
):
    """Selecciona factores para estudiar anclaje y libertad de gauge."""

    factores = list(graph.graph["factor_order"])
    if not incluir_observaciones_conocidas:
        filtrados = []
        for nombre in factores:
            factor = obtener_factor(graph, nombre)
            if (
                factor["factor_type"] == "landmark_observation"
                and factor["landmark_name"] in graph.graph["known_landmarks"]
            ):
                continue
            filtrados.append(nombre)
        factores = filtrados
    if incluir_prior:
        factores = ["prior_x0"] + factores
    return factores
```

#### Ensamblar sistema

Ensambla residuos, J, información efectiva, H, g y costes.

```python
def ensamblar_sistema(
    graph,
    estado,
    incluir_prior=True,
    incluir_observaciones_conocidas=True,
    usar_robustez=True,
):
    """Ensambla residuos, J, información efectiva, H, g y costes."""

    estado = copiar_estado(estado)
    factores = seleccionar_factores(
        graph,
        incluir_prior=incluir_prior,
        incluir_observaciones_conocidas=incluir_observaciones_conocidas,
    )
    dimensiones = [
        len(calcular_residuo_factor(graph, nombre, estado))
        for nombre in factores
    ]
    numero_filas = int(sum(dimensiones))
    numero_columnas = int(graph.graph["state_dimension"])

    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion = np.zeros((numero_filas, numero_filas), dtype=float)
    factor_slices = {}
    robust_weights = {}
    cost_by_type = {
        "pose_prior": 0.0,
        "odometry": 0.0,
        "landmark_observation_known": 0.0,
        "landmark_observation_unknown": 0.0,
    }

    fila = 0
    for factor_name, dimension in zip(factores, dimensiones):
        filas = slice(fila, fila + dimension)
        fila += dimension
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, estado)
        residual[filas] = residuo

        peso = 1.0
        kernel = factor.get("robust_kernel")
        if usar_robustez and kernel and kernel.get("type") == "huber":
            peso = calcular_peso_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
            coste_factor = calcular_coste_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
        else:
            coste_factor = 0.5 * float(
                residuo.T @ factor["information"] @ residuo
            )

        informacion[filas, filas] = peso * factor["information"]
        robust_weights[factor_name] = peso

        tipo_coste = factor["factor_type"]
        if tipo_coste == "landmark_observation":
            tipo_coste += (
                "_known"
                if factor["landmark_name"] in graph.graph["known_landmarks"]
                else "_unknown"
            )
        cost_by_type[tipo_coste] += coste_factor

        bloques = calcular_jacobianos_locales_numericos(
            graph,
            factor_name,
            estado,
        )
        for variable, bloque in bloques.items():
            columnas = graph.graph["variable_slices"][variable]
            jacobiano[filas, columnas] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion @ jacobiano
    gradiente = jacobiano.T @ informacion @ residual
    coste = float(sum(cost_by_type.values()))

    return {
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "cost_by_type": cost_by_type,
        "robust_weights": robust_weights,
    }
```

#### Calcular coste total

Calcula el coste robusto del grafo completo.

```python
def calcular_coste_total(graph, estado):
    """Calcula el coste robusto del grafo completo."""

    return float(ensamblar_sistema(graph, estado)["cost"])
```

#### Aplicar incremento estado

Aplica un vector global de incrementos locales.

```python
def aplicar_incremento_estado(graph, estado, incremento):
    """Aplica un vector global de incrementos locales."""

    estado = copiar_estado(estado)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (graph.graph["state_dimension"],):
        raise ValueError("La dimensión del incremento no coincide con el estado.")
    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe ser finito.")

    resultado = copiar_estado(estado)
    for nombre in graph.graph["variable_order"]:
        delta = incremento[graph.graph["variable_slices"][nombre]]
        resultado = aplicar_perturbacion_variable(
            graph,
            resultado,
            nombre,
            delta,
        )
    return resultado
```

### 6.4.45.5. Métricas, anclaje y estructura algebraica

Las métricas separan:

```text
error de poses

error angular

error de landmarks desconocidos

error de observaciones
```

El análisis de anclaje compara tres sistemas:

```text
solo restricciones relativas

restricciones con landmarks conocidos

sistema completo con prior
```

El complemento de Schur elimina temporalmente los incrementos de landmarks desconocidos.

#### Calcular metricas poses

Calcula errores de posición y orientación de las poses.

```python
def calcular_metricas_poses(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación de las poses."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2],
        axis=1,
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2],
                trayectoria[:, 2],
            )
        ],
        dtype=float,
    )

    return {
        "position_errors": errores_posicion,
        "orientation_errors": errores_angulo,
        "position_rmse": float(np.sqrt(np.mean(errores_posicion**2))),
        "position_mae": float(np.mean(errores_posicion)),
        "position_max": float(np.max(errores_posicion)),
        "orientation_rmse_deg": float(
            np.rad2deg(np.sqrt(np.mean(errores_angulo**2)))
        ),
        "orientation_max_deg": float(
            np.rad2deg(np.max(np.abs(errores_angulo)))
        ),
    }
```

#### Calcular metricas landmarks

Calcula errores de posición para landmarks seleccionados.

```python
def calcular_metricas_landmarks(
    landmarks_reales,
    landmarks_estimados,
    nombres=LANDMARKS_DESCONOCIDOS,
):
    """Calcula errores de posición para landmarks seleccionados."""

    reales = validar_landmarks(landmarks_reales, "landmarks reales")
    estimados = validar_landmarks(landmarks_estimados, "landmarks estimados")
    errores = {
        nombre: float(np.linalg.norm(estimados[nombre] - reales[nombre]))
        for nombre in nombres
    }
    valores = np.asarray(list(errores.values()), dtype=float)
    return {
        "errors": errores,
        "rmse": float(np.sqrt(np.mean(valores**2))),
        "mae": float(np.mean(valores)),
        "max": float(np.max(valores)),
    }
```

#### Calcular metricas observaciones

Calcula RMSE cartesiano de todos los factores pose-landmark.

```python
def calcular_metricas_observaciones(graph, estado):
    """Calcula RMSE cartesiano de todos los factores pose-landmark."""

    residuos = []
    conocidos = []
    desconocidos = []
    for nombre in graph.graph["observation_order"]:
        factor = obtener_factor(graph, nombre)
        residuo = calcular_residuo_factor(graph, nombre, estado)
        norma = float(np.linalg.norm(residuo))
        residuos.append(norma)
        if factor["landmark_name"] in graph.graph["known_landmarks"]:
            conocidos.append(norma)
        else:
            desconocidos.append(norma)

    def rmse(valores):
        valores = np.asarray(valores, dtype=float)
        return float(np.sqrt(np.mean(valores**2))) if len(valores) else 0.0

    return {
        "errors": np.asarray(residuos, dtype=float),
        "rmse": rmse(residuos),
        "known_rmse": rmse(conocidos),
        "unknown_rmse": rmse(desconocidos),
        "max": float(np.max(residuos)) if residuos else 0.0,
    }
```

#### Analizar anclaje

Compara gauge relativo, anclaje por landmarks conocidos y prior.

```python
def analizar_anclaje(graph, estado):
    """Compara gauge relativo, anclaje por landmarks conocidos y prior."""

    relativo = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=False,
        incluir_observaciones_conocidas=False,
    )["jacobian"]
    referencias = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=False,
        incluir_observaciones_conocidas=True,
    )["jacobian"]
    completo = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=True,
        incluir_observaciones_conocidas=True,
    )["jacobian"]

    def info(matriz):
        rango = int(np.linalg.matrix_rank(matriz, tol=1e-7))
        dimension = matriz.shape[1]
        return {
            "shape": matriz.shape,
            "rank": rango,
            "nullity": dimension - rango,
        }

    return {
        "relative_only": info(relativo),
        "known_landmarks": info(referencias),
        "full": info(completo),
    }
```

#### Complemento de Schur

Elimina los incrementos de landmarks desconocidos del sistema.

```python
def calcular_complemento_schur(graph, sistema):
    """Elimina los incrementos de landmarks desconocidos del sistema."""

    hessiana = np.asarray(sistema["hessian"], dtype=float)
    gradiente = np.asarray(sistema["gradient"], dtype=float)
    dimension_poses = int(graph.graph["pose_dimension"])

    h_pp = hessiana[:dimension_poses, :dimension_poses]
    h_pl = hessiana[:dimension_poses, dimension_poses:]
    h_lp = hessiana[dimension_poses:, :dimension_poses]
    h_ll = hessiana[dimension_poses:, dimension_poses:]
    g_p = gradiente[:dimension_poses]
    g_l = gradiente[dimension_poses:]

    if h_ll.size == 0:
        raise ValueError("No existen landmarks variables para eliminar.")

    h_ll_regularizada = h_ll + 1e-10 * np.eye(h_ll.shape[0])
    solucion_hlp = np.linalg.solve(h_ll_regularizada, h_lp)
    solucion_gl = np.linalg.solve(h_ll_regularizada, g_l)

    h_reducida = h_pp - h_pl @ solucion_hlp
    g_reducido = g_p - h_pl @ solucion_gl
    return {
        "H_pp": h_pp,
        "H_pl": h_pl,
        "H_lp": h_lp,
        "H_ll": h_ll,
        "g_p": g_p,
        "g_l": g_l,
        "reduced_hessian": h_reducida,
        "reduced_gradient": g_reducido,
        "pose_dimension": dimension_poses,
        "landmark_dimension": h_ll.shape[0],
        "full_dimension": hessiana.shape[0],
    }
```

### 6.4.45.6. Optimización y resultado

La optimización resuelve iterativamente:

$$
\left(
H+\lambda D
\right)
\Delta Y
=
-g
$$

El estado contiene incrementos de poses y landmarks desconocidos.

Los landmarks conocidos no reciben incrementos.

#### Resolución de Levenberg-Marquardt

Resuelve el sistema amortiguado de Levenberg-Marquardt.

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)
    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene una dimensión incorrecta.")
    if not np.isfinite(damping) or damping <= 0.0:
        raise ValueError("El damping debe ser positivo y finito.")

    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)
    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]

    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento calculado no es finito.")
    return incremento
```

#### Optimización conjunta

Optimiza poses y landmarks desconocidos con Levenberg-Marquardt.

```python
def optimizar_grafo_landmarks(graph, estado_inicial, max_iteraciones=MAX_ITERACIONES):
    """Optimiza poses y landmarks desconocidos con Levenberg-Marquardt."""

    estado = copiar_estado(estado_inicial)
    damping = LAMBDA_INICIAL
    history = []
    converged = False
    estado_real = obtener_estado(graph, "true_pose", "true_position")

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, estado)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(12):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(graph, estado, incremento)
            sistema_candidato = ensamblar_sistema(graph, candidato)
            coste_candidato = sistema_candidato["cost"]

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "state_before": copiar_estado(estado),
                "state_candidate": copiar_estado(candidato),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": coste_candidato < coste_antes,
            }

            if coste_candidato < coste_antes:
                estado = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, estado)
        metricas_poses = calcular_metricas_poses(
            estado_real["poses"],
            estado["poses"],
        )
        metricas_landmarks = calcular_metricas_landmarks(
            estado_real["landmarks"],
            estado["landmarks"],
        )
        metricas_observaciones = calcular_metricas_observaciones(graph, estado)

        mejor_intento.update(
            {
                "state_after": copiar_estado(estado),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "pose_rmse_after": metricas_poses["position_rmse"],
                "angle_rmse_after_deg": metricas_poses["orientation_rmse_deg"],
                "landmark_rmse_after": metricas_landmarks["rmse"],
                "observation_rmse_after": metricas_observaciones["rmse"],
                "minimum_observation_weight": min(
                    sistema_despues["robust_weights"].values()
                ),
            }
        )
        history.append(mejor_intento)

        if not aceptado:
            break

        mejora_relativa = (
            coste_antes - sistema_despues["cost"]
        ) / max(coste_antes, 1.0)
        if mejor_intento["step_norm"] < TOLERANCIA_INCREMENTO:
            converged = True
            break
        if mejora_relativa < TOLERANCIA_COSTE_RELATIVO:
            converged = True
            break

    return {
        "initial_state": copiar_estado(estado_inicial),
        "optimized_state": copiar_estado(estado),
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, estado),
    }
```

#### Construcción del resultado completo

Construye, optimiza y resume el ejemplo completo.

```python
def crear_resultado_landmarks_slam():
    """Construye, optimiza y resume el ejemplo completo."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )
    landmarks_reales = crear_landmarks_reales()
    observaciones = crear_observaciones_landmarks(
        trayectoria_real,
        landmarks_reales,
    )
    landmarks_iniciales = crear_estimaciones_iniciales_landmarks(
        landmarks_reales,
        observaciones,
        trayectoria_inicial,
    )
    graph = crear_pose_landmark_graph(
        trayectoria_real,
        trayectoria_inicial,
        landmarks_reales,
        landmarks_iniciales,
        odometria,
        observaciones,
    )

    estado_real = obtener_estado(graph, "true_pose", "true_position")
    estado_inicial = obtener_estado(graph, "initial_estimate", "initial_estimate")
    sistema_inicial = ensamblar_sistema(graph, estado_inicial)
    metricas_poses_iniciales = calcular_metricas_poses(
        estado_real["poses"],
        estado_inicial["poses"],
    )
    metricas_landmarks_iniciales = calcular_metricas_landmarks(
        estado_real["landmarks"],
        estado_inicial["landmarks"],
    )
    metricas_observaciones_iniciales = calcular_metricas_observaciones(
        graph,
        estado_inicial,
    )

    optimization = optimizar_grafo_landmarks(graph, estado_inicial)
    estado_optimizado = optimization["optimized_state"]
    actualizar_estimaciones_grafo(graph, estado_optimizado)
    sistema_final = ensamblar_sistema(graph, estado_optimizado)
    metricas_poses_finales = calcular_metricas_poses(
        estado_real["poses"],
        estado_optimizado["poses"],
    )
    metricas_landmarks_finales = calcular_metricas_landmarks(
        estado_real["landmarks"],
        estado_optimizado["landmarks"],
    )
    metricas_observaciones_finales = calcular_metricas_observaciones(
        graph,
        estado_optimizado,
    )
    anclaje = analizar_anclaje(graph, estado_optimizado)
    schur = calcular_complemento_schur(graph, sistema_final)

    return {
        "graph": graph,
        "true_state": estado_real,
        "initial_state": estado_inicial,
        "optimized_state": estado_optimizado,
        "odometry": odometria,
        "observations": observaciones,
        "observation_counts": contar_observaciones_por_landmark(observaciones),
        "initial_system": sistema_inicial,
        "final_system": sistema_final,
        "initial_pose_metrics": metricas_poses_iniciales,
        "final_pose_metrics": metricas_poses_finales,
        "initial_landmark_metrics": metricas_landmarks_iniciales,
        "final_landmark_metrics": metricas_landmarks_finales,
        "initial_observation_metrics": metricas_observaciones_iniciales,
        "final_observation_metrics": metricas_observaciones_finales,
        "optimization": optimization,
        "anchoring": anclaje,
        "schur": schur,
    }
```

### 6.4.45.7. Validaciones finales

Las validaciones comprueban la geometría, la topología, las dimensiones matriciales, el anclaje y la disminución de los errores.

#### Validar visibilidad

Comprueba visibilidad y redundancia de las observaciones.

```python
def validar_visibilidad(resultado):
    """Comprueba visibilidad y redundancia de las observaciones."""

    conteo = resultado["observation_counts"]
    for nombre in resultado["true_state"]["landmarks"]:
        if conteo.get(nombre, 0) < 2:
            raise ValueError(f"{nombre} debe observarse al menos dos veces.")

    for observacion in resultado["observations"]:
        indice_pose = int(observacion["pose_name"][1:])
        visibilidad = landmark_visible(
            resultado["true_state"]["poses"][indice_pose],
            resultado["true_state"]["landmarks"][observacion["landmark_name"]],
        )
        if not visibilidad["visible"]:
            raise ValueError("Se ha almacenado una observación fuera de visibilidad.")
```

#### Validar grafo

Comprueba nodos, factores, tipos y conectividad.

```python
def validar_grafo(resultado):
    """Comprueba nodos, factores, tipos y conectividad."""

    graph = resultado["graph"]
    if graph.number_of_nodes() != NUMERO_POSES + 6:
        raise ValueError("Debe existir un nodo por pose y landmark.")
    if len(graph.graph["known_landmarks"]) != 2:
        raise ValueError("Deben existir dos landmarks conocidos.")
    if len(graph.graph["unknown_landmarks"]) != 4:
        raise ValueError("Deben existir cuatro landmarks desconocidos.")
    if graph.graph["state_dimension"] != 3 * NUMERO_POSES + 2 * 4:
        raise ValueError("La dimensión global del estado es incorrecta.")
    if not nx.is_connected(graph):
        raise ValueError("El grafo pose-landmark debe ser conectado.")

    for nombre in graph.graph["known_landmarks"]:
        datos = graph.nodes[nombre]
        if not datos["fixed"] or nombre in graph.graph["variable_order"]:
            raise ValueError("Un landmark conocido debe permanecer fuera del estado.")
    for nombre in graph.graph["unknown_landmarks"]:
        datos = graph.nodes[nombre]
        if datos["fixed"] or nombre not in graph.graph["variable_order"]:
            raise ValueError("Un landmark desconocido debe ser variable.")

    for factor_name in ["prior_x0"] + graph.graph["factor_order"]:
        factor = obtener_factor(graph, factor_name)
        cov = factor["covariance"]
        info = factor["information"]
        if not np.allclose(cov @ info, np.eye(len(cov)), atol=1e-9):
            raise ValueError("Covarianza e información no son inversas.")
        for variable in factor["variables"]:
            if variable not in graph:
                raise ValueError("Un factor referencia una variable inexistente.")
```

#### Validar sistema

Valida dimensiones, ensamblaje, gauge y complemento de Schur.

```python
def validar_sistema(resultado):
    """Valida dimensiones, ensamblaje, gauge y complemento de Schur."""

    graph = resultado["graph"]
    sistema = resultado["final_system"]
    j = sistema["jacobian"]
    h = sistema["hessian"]
    omega = sistema["information"]
    e = sistema["residual"]
    g = sistema["gradient"]

    expected_columns = graph.graph["state_dimension"]
    expected_rows = 3 + 3 * (NUMERO_POSES - 1) + 2 * len(resultado["observations"])
    if j.shape != (expected_rows, expected_columns):
        raise ValueError("La forma del jacobiano global es incorrecta.")
    if h.shape != (expected_columns, expected_columns):
        raise ValueError("La forma de la Hessiana es incorrecta.")
    if not np.allclose(h, h.T, atol=1e-8):
        raise ValueError("La Hessiana debe ser simétrica.")
    if not np.allclose(h, j.T @ omega @ j, atol=1e-8):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(g, j.T @ omega @ e, atol=1e-8):
        raise ValueError("g no coincide con JᵀΩe.")

    anclaje = resultado["anchoring"]
    if anclaje["relative_only"]["nullity"] != 3:
        raise ValueError("El sistema relativo debe conservar tres grados de gauge.")
    if anclaje["known_landmarks"]["nullity"] != 0:
        raise ValueError("Los landmarks conocidos deben eliminar el gauge.")
    if anclaje["full"]["nullity"] != 0:
        raise ValueError("El sistema completo debe tener rango total.")

    schur = resultado["schur"]
    if schur["pose_dimension"] != 3 * NUMERO_POSES:
        raise ValueError("La dimensión de poses en Schur es incorrecta.")
    if schur["landmark_dimension"] != 2 * len(LANDMARKS_DESCONOCIDOS):
        raise ValueError("La dimensión de landmarks en Schur es incorrecta.")
    if schur["reduced_hessian"].shape != (
        3 * NUMERO_POSES,
        3 * NUMERO_POSES,
    ):
        raise ValueError("La Hessiana reducida tiene una forma incorrecta.")
    if not np.allclose(
        schur["reduced_hessian"],
        schur["reduced_hessian"].T,
        atol=1e-7,
    ):
        raise ValueError("La Hessiana reducida debe ser simétrica.")
```

#### Validar optimizacion

Comprueba que el ajuste mejora trayectoria, landmarks y observaciones.

```python
def validar_optimizacion(resultado):
    """Comprueba que el ajuste mejora trayectoria, landmarks y observaciones."""

    if resultado["final_system"]["cost"] >= resultado["initial_system"]["cost"]:
        raise ValueError("El coste final debe ser menor que el inicial.")
    if (
        resultado["final_pose_metrics"]["position_rmse"]
        >= resultado["initial_pose_metrics"]["position_rmse"]
    ):
        raise ValueError("El RMSE de poses debe disminuir.")
    if (
        resultado["final_landmark_metrics"]["rmse"]
        >= resultado["initial_landmark_metrics"]["rmse"]
    ):
        raise ValueError("El RMSE de landmarks debe disminuir.")
    if (
        resultado["final_observation_metrics"]["rmse"]
        >= resultado["initial_observation_metrics"]["rmse"]
    ):
        raise ValueError("El error de observación debe disminuir.")

    for nombre in LANDMARKS_CONOCIDOS:
        if not np.allclose(
            resultado["initial_state"]["landmarks"][nombre],
            resultado["optimized_state"]["landmarks"][nombre],
            atol=1e-12,
        ):
            raise ValueError("Los landmarks conocidos no deben moverse.")

    costes = [
        entrada["cost_after"]
        for entrada in resultado["optimization"]["history"]
        if entrada["accepted"]
    ]
    if any(b >= a for a, b in zip(costes[:-1], costes[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

#### Validar resultados

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(resultado, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_visibilidad(resultado)
    validar_grafo(resultado)
    validar_sistema(resultado)
    validar_optimizacion(resultado)

    if len(states) < 60:
        raise ValueError("La demostración necesita suficientes estados didácticos.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if states[-1]["current_state"] is None:
        raise ValueError("El resumen debe contener el estado optimizado.")

    graph = resultado["graph"]
    return {
        "pose_count": NUMERO_POSES,
        "landmark_count": 6,
        "known_landmark_count": len(LANDMARKS_CONOCIDOS),
        "unknown_landmark_count": len(LANDMARKS_DESCONOCIDOS),
        "odometry_count": NUMERO_POSES - 1,
        "observation_count": len(resultado["observations"]),
        "observation_counts": dict(resultado["observation_counts"]),
        "state_dimension": graph.graph["state_dimension"],
        "factor_count": 1 + len(graph.graph["factor_order"]),
        "state_count": len(states),
        "iterations": resultado["optimization"]["iterations"],
        "converged": resultado["optimization"]["converged"],
        "initial_cost": resultado["initial_system"]["cost"],
        "final_cost": resultado["final_system"]["cost"],
        "initial_pose_rmse": resultado["initial_pose_metrics"]["position_rmse"],
        "final_pose_rmse": resultado["final_pose_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_pose_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_pose_metrics"]["orientation_rmse_deg"],
        "initial_landmark_rmse": resultado["initial_landmark_metrics"]["rmse"],
        "final_landmark_rmse": resultado["final_landmark_metrics"]["rmse"],
        "initial_observation_rmse": resultado["initial_observation_metrics"]["rmse"],
        "final_observation_rmse": resultado["final_observation_metrics"]["rmse"],
        "relative_rank": resultado["anchoring"]["relative_only"]["rank"],
        "relative_nullity": resultado["anchoring"]["relative_only"]["nullity"],
        "known_rank": resultado["anchoring"]["known_landmarks"]["rank"],
        "known_nullity": resultado["anchoring"]["known_landmarks"]["nullity"],
        "full_rank": resultado["anchoring"]["full"]["rank"],
        "full_nullity": resultado["anchoring"]["full"]["nullity"],
        "jacobian_shape": resultado["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_system"]["hessian"].shape,
        "schur_shape": resultado["schur"]["reduced_hessian"].shape,
    }
```

---

### Resultados del grafo creado

#### Conteo de observaciones

| Landmark | Tipo | Observaciones |
|---|---|---:|
| `l0` | conocido y fijo | `3` |
| `l1` | conocido y fijo | `8` |
| `l2` | desconocido y variable | `6` |
| `l3` | desconocido y variable | `10` |
| `l4` | desconocido y variable | `9` |
| `l5` | desconocido y variable | `10` |

Los landmarks desconocidos tienen múltiples observaciones, lo que permite estimar su posición con redundancia.

#### Posiciones de los landmarks

| Landmark | Posición real | Estimación inicial | Estimación final | Se optimiza |
|---|---|---|---|:---:|
| `l0` | `(-3.250000, 2.150000)` | `(-3.250000, 2.150000)` | `(-3.250000, 2.150000)` | no |
| `l1` | `(3.050000, -2.050000)` | `(3.050000, -2.050000)` | `(3.050000, -2.050000)` | no |
| `l2` | `(-3.550000, -1.750000)` | `(-3.339977, -1.731662)` | `(-3.545144, -1.746178)` | sí |
| `l3` | `(-0.850000, 2.350000)` | `(-0.823025, 2.497561)` | `(-0.844448, 2.353498)` | sí |
| `l4` | `(1.350000, -2.200000)` | `(1.402983, -1.897574)` | `(1.351877, -2.194922)` | sí |
| `l5` | `(3.750000, 1.950000)` | `(3.572501, 2.404270)` | `(3.760036, 1.948987)` | sí |

Los landmarks conocidos conservan exactamente su posición.

Los landmarks desconocidos se desplazan desde su inicialización hasta una posición compatible con todas sus observaciones.

#### Coste por tipo de factor

| Tipo de factor | Coste inicial | Coste final |
|---|---:|---:|
| `pose_prior` | `0.000000000000` | `0.016973543522` |
| `odometry` | `0.000000000000` | `0.338377574412` |
| `landmark_observation_known` | `67.236938581359` | `0.215511208521` |
| `landmark_observation_unknown` | `94.051539581699` | `0.665890789453` |

La trayectoria inicial se obtiene integrando exactamente las mediciones de odometría.

Por ello, el coste odométrico inicial es prácticamente cero.

La inconsistencia inicial aparece principalmente en las observaciones de landmarks.

La optimización permite pequeños residuos de odometría para reducir de manera global los errores pose-landmark.

#### Métricas antes y después

| Métrica | Inicial | Final |
|---|---:|---:|
| Coste total | `161.288478163` | `1.236753116` |
| RMSE de posición de poses | `0.220038504 m` | `0.011611172 m` |
| RMSE angular | `2.207686093°` | `0.109460483°` |
| RMSE de landmarks desconocidos | `0.315865259 m` | `0.007285562 m` |
| RMSE de observaciones | `0.198609042 m` | `0.014681971 m` |

```text
reducción del coste:
99.233204 %

reducción del RMSE de poses:
94.723118 %

reducción del RMSE de landmarks:
97.693459 %

reducción del RMSE de observaciones:
92.607602 %
```

#### Evolución de la optimización

| Iteración | Coste antes | Coste después | RMSE poses | RMSE landmarks | RMSE observaciones | $\lambda$ | $\lVert\Delta Y\rVert$ | Aceptada |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `1` | `161.288478163057` | `1.508683968452` | `0.016637877 m` | `0.016534681 m` | `0.016841023 m` | `0.001` | `1.02357222135` | `sí` |
| `2` | `1.508683968452` | `1.236754613418` | `0.011623186 m` | `0.007307279 m` | `0.014681279 m` | `0.00032` | `0.0369515579476` | `sí` |
| `3` | `1.236754613418` | `1.236753115926` | `0.011611208 m` | `0.007285616 m` | `0.014681970 m` | `0.0001024` | `0.000114021822744` | `sí` |
| `4` | `1.236753115926` | `1.236753115909` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` | `3.2768e-05` | `3.27368798014e-07` | `sí` |
| `5` | `1.236753115909` | `1.236753115909` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` | `1.048576e-05` | `1.17991223576e-09` | `sí` |

La primera iteración produce la corrección principal.

Las iteraciones posteriores refinan poses y landmarks hasta que la norma del incremento es prácticamente nula.

#### Anclaje y libertad de gauge

| Sistema | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Solo restricciones relativas | `(109, 50)` | `47` | `3` |
| Con landmarks conocidos | `(131, 50)` | `50` | `0` |
| Sistema completo | `(134, 50)` | `50` | `0` |

Sin prior y sin observaciones hacia landmarks conocidos quedan tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

Las observaciones hacia `l0` y `l1` eliminan esa libertad porque ambos landmarks poseen posiciones globales fijas.

#### Dimensiones del sistema

```text
variables de poses:
14 × 3 = 42

variables de landmarks desconocidos:
4 × 2 = 8

estado completo:
50

filas de prior:
3

filas de odometría:
13 × 3 = 39

filas de observaciones:
46 × 2 = 92

filas totales:
134
```

Por tanto:

$$
J\in\mathbb{R}^{134\times50}
$$

$$
H\in\mathbb{R}^{50\times50}
$$

#### Complemento de Schur

La partición utilizada es:

$$
H=
\begin{bmatrix}
H_{pp}&H_{pl}\\
H_{lp}&H_{ll}
\end{bmatrix}
$$

La Hessiana reducida sobre poses es:

$$
H_{\mathrm{red}}
=
H_{pp}
-
H_{pl}H_{ll}^{-1}H_{lp}
$$

Sus dimensiones son:

```text
H completa:
50 × 50

bloque de poses:
42 × 42

bloque de landmarks:
8 × 8

H reducida:
42 × 42
```

El complemento de Schur muestra cómo los landmarks pueden eliminarse temporalmente del sistema lineal sin perder su efecto sobre las poses.

#### Resumen de la validación

| Magnitud | Resultado |
|---|---:|
| Poses | `14` |
| Landmarks | `6` |
| Landmarks conocidos | `2` |
| Landmarks desconocidos | `4` |
| Odometrías | `13` |
| Observaciones | `46` |
| Factores totales | `60` |
| Dimensión del estado | `50` |
| Estados didácticos | `71` |
| Iteraciones | `5` |
| Convergencia | `sí` |
| Forma de J | `(134, 50)` |
| Forma de H | `(50, 50)` |
| Forma de Schur | `(42, 42)` |

La idea central del código es:

```text
la odometría crea una trayectoria inicial con deriva

las observaciones conectan poses y landmarks

los landmarks conocidos fijan referencias globales

los landmarks desconocidos amplían el estado

la optimización mueve poses y landmarks variables

los landmarks conocidos permanecen inmóviles

el complemento de Schur reduce el sistema sobre poses
```

---

### 6.4.46. Resultado visual

![Landmarks en SLAM: geometría real, estimación inicial y resultado optimizado](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/04_landmarks_slam.png)

La figura resume el experimento en tres paneles.

#### Panel izquierdo: geometría real

Muestra:

- la trayectoria real;
- las catorce poses;
- las orientaciones del robot;
- los seis landmarks;
- las líneas de observación válidas;
- la diferencia entre landmarks conocidos y desconocidos.

Las líneas pose-landmark solo aparecen cuando la referencia está dentro del campo de visión y del alcance del sensor.

#### Panel central: estimación inicial

Muestra:

- la trayectoria obtenida por odometría;
- la deriva acumulada;
- los landmarks conocidos en su posición exacta;
- los landmarks desconocidos inicializados desde las observaciones;
- las inconsistencias entre poses, referencias y mediciones.

Los landmarks `l0` y `l1` ya actúan como referencias globales.

Los landmarks `l2`, `l3`, `l4` y `l5` comienzan desplazados.

#### Panel derecho: resultado optimizado

Muestra:

- la trayectoria corregida;
- las poses optimizadas;
- los landmarks desconocidos corregidos;
- los landmarks conocidos sin movimiento;
- las observaciones pose-landmark satisfechas de forma coherente.

La optimización reduce:

```text
RMSE de poses:
0.220039 m
→
0.011611 m

RMSE de landmarks:
0.315865 m
→
0.007286 m

RMSE de observaciones:
0.198609 m
→
0.014682 m
```

La imagen deja claro que:

```text
los landmarks conocidos
permanecen fijos

las poses
se corrigen

los landmarks desconocidos
también se corrigen
```

La gráfica inferior muestra la evolución normalizada del coste y de los errores.

El mayor cambio se produce durante la primera iteración.

---

### 6.4.47. Vídeo o demostración visual

[04_landmarks_slam.webm](https://github.com/user-attachments/assets/892b761a-94d6-4ce1-9662-f10e93900026)

El vídeo graba la demostración completa desde la aparición del entorno hasta el resultado optimizado.

La secuencia comienza presentando:

```text
poses = estados del robot

landmarks = referencias del entorno

observaciones = aristas pose-landmark
```

Después aparecen los seis landmarks.

Se distinguen:

```text
l0 y l1:
conocidos y fijos

l2, l3, l4 y l5:
desconocidos y variables
```

El robot avanza pose a pose.

En cada posición se muestra:

- su orientación;
- el campo de visión;
- el alcance;
- los landmarks visibles;
- las nuevas líneas de observación;
- el identificador de cada referencia.

La trayectoria odométrica acumula deriva mientras se incorporan las trece mediciones consecutivas.

Cuando aparece un landmark conocido, la observación relaciona la pose con una posición global fija.

Cuando aparece por primera vez un landmark desconocido, se crea una estimación inicial.

Las observaciones posteriores refinan esa estimación.

El vídeo muestra progresivamente una estructura como:

```text
x2 ─ l2

x3 ─ l2

x4 ─ l2
```

Esto deja claro que un mismo landmark conecta varias poses.

Después se presenta el grafo completo:

```text
14 poses

6 landmarks

13 odometrías

46 observaciones

1 prior
```

Comienza la optimización conjunta.

En cada iteración se muestran:

```text
coste total

RMSE de poses

RMSE de landmarks

RMSE de observaciones

damping

norma del incremento

aceptación del paso
```

La evolución principal es:

| Iteración | Coste | RMSE poses | RMSE landmarks | RMSE observaciones |
|---:|---:|---:|---:|---:|
| `0` | `161.288478163` | `0.220038504 m` | `0.315865259 m` | `0.198609042 m` |
| `1` | `1.508683968` | `0.016637877 m` | `0.016534681 m` | `0.016841023 m` |
| `2` | `1.236754613` | `0.011623186 m` | `0.007307279 m` | `0.014681279 m` |
| `3` | `1.236753116` | `0.011611208 m` | `0.007285616 m` | `0.014681970 m` |
| `4` | `1.236753116` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` |
| `5` | `1.236753116` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` |

Durante la primera iteración se observa un movimiento apreciable de la trayectoria y de los landmarks desconocidos.

Los landmarks conocidos permanecen inmóviles durante toda la animación.

Las iteraciones restantes refinan la solución hasta alcanzar:

```text
coste:
1.236753

RMSE de poses:
0.011611 m

RMSE de landmarks:
0.007286 m

RMSE de observaciones:
0.014682 m
```

El vídeo termina mostrando simultáneamente:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada

landmarks reales

landmarks iniciales

landmarks optimizados

landmarks conocidos fijos

líneas de observación

curvas de convergencia
```

El mensaje final es:

```text
las observaciones conectan
trayectoria y mapa

los landmarks conocidos
aportan anclaje global

los landmarks desconocidos
se estiman junto con las poses

la optimización conjunta
reduce la deriva y mejora el mapa
```

---

### 6.4.48. Resumen rápido

- Un landmark es una referencia estable del entorno.
- Puede ser puntual, geométrico, visual o semántico.
- Un landmark puede ser conocido.
- También puede ser una variable desconocida.
- Las poses y landmarks forman tipos distintos de nodos.
- Las observaciones crean aristas pose-landmark.
- El grafo de observaciones es bipartito.
- La medición depende del sensor.
- Puede medirse posición relativa.
- Puede medirse rango.
- Puede medirse rumbo.
- Puede medirse rango y rumbo.
- Una cámara mide normalmente píxeles.
- La función de medición predice la observación.
- El residuo compara medida y predicción.
- La covarianza representa incertidumbre.
- La información pondera el factor.
- Un landmark conocido restringe la pose.
- Un landmark desconocido amplía el estado.
- Un landmark parcialmente conocido admite un prior.
- Una observación monocular no determina profundidad.
- La triangulación utiliza varias vistas.
- La línea base condiciona la profundidad.
- La profundidad inversa ayuda con puntos lejanos.
- Un landmark observado una vez es débil.
- Varias observaciones crean redundancia.
- Un landmark compartido conecta poses.
- Puede actuar como cierre indirecto.
- La asociación de datos es esencial.
- Una asociación incorrecta produce un outlier.
- El detector localiza características.
- El descriptor ayuda a identificarlas.
- OpenCV puede participar en detección y geometría.
- AprilTags aportan identidad explícita.
- Un AprilTag conocido puede anclar el sistema.
- Un AprilTag desconocido puede mapearse.
- Los landmarks visuales pueden ser puntos 3D.
- Los landmarks semánticos representan objetos.
- Los mapas semánticos combinan significado y geometría.
- Los objetos dinámicos no son buenas referencias estáticas.
- Cada factor depende de una pose y un landmark.
- El jacobiano contiene dos bloques por observación.
- La Hessiana conserva estructura dispersa.
- Puede eliminarse temporalmente el bloque de landmarks.
- El complemento de Schur reduce el sistema.
- Sin referencia global existe gauge.
- Un prior o landmark conocido elimina el gauge.
- Los kernels robustos limitan asociaciones incorrectas.
- El front-end detecta y asocia.
- El back-end optimiza poses y mapa.

---

### 6.4.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Introduce trayectoria, sensores y deriva |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Compara grafos solo de poses con grafos pose-landmark |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Un landmark compartido puede generar una relación de largo alcance |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta poses, landmarks y factores |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la función de observación |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Integra observaciones en el objetivo |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Pondera las mediciones |
| [5.5. Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | Ancla poses o landmarks conocidos |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Ajusta trayectoria y mapa |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Explica los bloques pose-landmark |
| OpenCV | Detección, descripción, asociación y geometría visual |
| AprilTags | Landmarks identificables con pose relativa |
| Detección de características | Genera observaciones visuales |
| Descriptores | Permiten reconocer landmarks |
| Asociación de datos | Relaciona observaciones y variables |
| Triangulación | Inicializa puntos 3D |
| Bundle adjustment | Optimiza poses y landmarks visuales |
| Complemento de Schur | Elimina landmarks del sistema reducido |
| LiDAR | Detecta puntos, líneas, planos y reflectores |
| Mapas semánticos | Añaden clases y objetos al mapa |
| RANSAC | Rechaza correspondencias incorrectas |
| Kernels robustos | Reducen la influencia de outliers |
| Sensor de profundidad | Inicializa landmarks 3D directamente |
| Balizas | Proporcionan referencias identificables |
| GNSS | Puede complementar referencias globales |

---

### 6.4.50. Siguiente lectura recomendada

Después de comprender los landmarks, la continuidad natural es:

```text
sensor
→ detección

detección
→ descriptor

descriptor
→ asociación de datos

asociación
→ factor pose-landmark

factores
→ optimización conjunta

optimización
→ trayectoria y mapa
```

Las siguientes lecturas recomendadas son:

1. **Asociación de datos**  
   Para estudiar cómo se decide qué observación corresponde a cada landmark.

2. **Triangulación y geometría multivista**  
   Para inicializar landmarks visuales 3D.

3. **Bundle adjustment**  
   Para optimizar conjuntamente poses de cámara y puntos 3D.

4. **Complemento de Schur**  
   Para resolver eficientemente sistemas con muchos landmarks.

5. **AprilTags y marcadores fiduciales**  
   Para utilizar referencias con identidad explícita.

6. **OpenCV y detección de características**  
   Para conectar el modelo matemático con imágenes reales.

7. **Mapas semánticos**  
   Para representar objetos y regiones con significado.

8. **Landmarks dinámicos**  
   Para distinguir referencias estáticas de objetos móviles.

> **Idea de continuidad:**  
> Los landmarks permiten que el robot relacione su trayectoria con elementos persistentes del entorno. Cuando la referencia es conocida, aporta anclaje global. Cuando es desconocida, se convierte en una variable del mapa. Las observaciones repetidas conectan poses y landmarks, reducen incertidumbre y permiten estimar conjuntamente dónde está el robot y cómo está organizado el entorno.

---

<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

Una observación pose-landmark relaciona:

```text
la pose del robot

con

una referencia del entorno
```

La medición indica cómo percibe el sensor al landmark desde la pose actual.

La predicción indica cómo debería percibirse ese mismo landmark según las estimaciones actuales de pose y mapa.

El error de observación compara ambas cantidades:

```math
e_{ij}
=
\hat z_{ij}
-
z_{ij}
```

donde:

- $x_i$ es la pose del robot;
- $l_j$ es el landmark;
- $z_{ij}$ es la observación medida;
- $\hat z_{ij}=h(x_i,l_j)$ es la observación predicha;
- $e_{ij}$ es el residuo pose-landmark.

```text
medición:
lo que observó el sensor

predicción:
lo que debería observar
según el estado actual

residuo:
diferencia entre ambas
```

En un sensor de rango y rumbo:

```math
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
```

La predicción se calcula a partir de la geometría entre la pose y el landmark:

```math
\hat r_{ij}
=
\sqrt{
(l_{x_j}-p_{x_i})^2
+
(l_{y_j}-p_{y_i})^2
}
```

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left[
\operatorname{atan2}
\left(
l_{y_j}-p_{y_i},
l_{x_j}-p_{x_i}
\right)
-
\theta_i
\right]
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
\hat r_{ij}-r_{ij}\\
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
\end{bmatrix}
```

La normalización angular es imprescindible.

Dos ángulos próximos a $-\pi$ y $\pi$ pueden representar direcciones casi idénticas, aunque una resta directa produzca un error cercano a $2\pi$.

```mermaid
flowchart LR
    X["Pose estimada xi"]
    L["Landmark estimado lj"]
    H["Modelo h(xi, lj)"]
    P["Predicción ẑij"]
    Z["Medición zij"]
    E["Residuo eij"]
    C["Coste"]
    O["Optimización"]

    X --> H
    L --> H
    H --> P
    P --> E
    Z --> E
    E --> C
    C --> O
    O --> X
    O --> L

    click X "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click L "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados"
```

La idea central es:

```text
la geometría genera una predicción

el sensor genera una medición

la diferencia produce un residuo

la incertidumbre pondera ese residuo

la optimización modifica pose y landmark
para reducirlo
```

---

### 6.5.1. Idea central

Una observación pose-landmark no compara directamente dos posiciones globales.

Compara:

```text
una medición expresada
en el sistema del sensor

con

una predicción expresada
en ese mismo sistema
```

La condición más importante es:

```math
\text{medición y predicción}
```

deben representar la misma magnitud, con:

- la misma dimensión;
- las mismas unidades;
- el mismo orden de componentes;
- el mismo sistema de referencia;
- la misma convención angular.

---

### 6.5.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir una observación pose-landmark;
2. distinguir medición y predicción;
3. definir el residuo;
4. explicar una función de observación;
5. representar una pose 2D;
6. representar un landmark 2D;
7. calcular la diferencia global pose-landmark;
8. transformar esa diferencia al marco local;
9. calcular una predicción cartesiana;
10. calcular una predicción de rango;
11. calcular una predicción de rumbo;
12. calcular una predicción rango-rumbo;
13. normalizar errores angulares;
14. distinguir error geométrico y error ponderado;
15. interpretar una covarianza de observación;
16. interpretar una matriz de información;
17. calcular un error de Mahalanobis;
18. construir un coste de mínimos cuadrados;
19. separar error de distancia y error angular;
20. interpretar el signo del residuo;
21. mantener una convención consistente;
22. comprender el papel de la calibración;
23. reconocer errores extrínsecos;
24. reconocer errores intrínsecos;
25. comprender el marco del robot;
26. comprender el marco del sensor;
27. introducir una transformación sensor-robot;
28. interpretar el jacobiano respecto a la pose;
29. interpretar el jacobiano respecto al landmark;
30. comprender la linealización;
31. interpretar la sensibilidad angular;
32. interpretar la sensibilidad a la distancia;
33. reconocer observaciones degeneradas;
34. comprender el efecto del ruido;
35. reconocer outliers;
36. aplicar una función robusta;
37. comprender el rechazo de asociaciones incorrectas;
38. relacionar el residuo con la optimización;
39. distinguir landmark conocido y desconocido;
40. relacionar el error con calibración;
41. relacionar el error con visión;
42. relacionar el error con error de reproyección;
43. conectar el problema con bundle adjustment;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura geométrica;
47. planificar una animación opcional;
48. conectar el apartado con SLAM de landmarks;
49. conectar el apartado con incertidumbre;
50. preparar el siguiente bloque de optimización.

---

### 6.5.3. Variables del problema

En 2D, la pose del robot es:

```math
x_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
```

El landmark puntual es:

```math
l_j
=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}
\end{bmatrix}
```

La observación depende de ambas variables:

```math
z_{ij}
=
h(x_i,l_j)
+
n_{ij}
```

donde:

```math
n_{ij}
```

representa el ruido de medición.

---

### 6.5.4. Medición

La medición es el valor proporcionado por el sensor.

Ejemplos:

```text
rango:
3.42 m

rumbo:
18.7°

posición local:
(3.24 m, 1.06 m)

píxel:
(428 px, 217 px)
```

La medición no se calcula a partir de la estimación actual.

Procede de datos sensoriales.

---

### 6.5.5. Predicción

La predicción se calcula a partir del estado estimado.

```math
\hat z_{ij}
=
h(x_i,l_j)
```

Si cambia la pose:

```math
x_i
```

cambia la predicción.

Si el landmark es variable y cambia:

```math
l_j
```

también cambia la predicción.

---

### 6.5.6. Residuo

En este apartado se utilizará la convención:

```math
e_{ij}
=
\hat z_{ij}
-
z_{ij}
```

También es posible encontrar:

```math
e_{ij}
=
z_{ij}
-
\hat z_{ij}
```

Ambas convenciones son válidas si se mantienen de forma coherente en:

- residuos;
- jacobianos;
- gradiente;
- pruebas;
- documentación.

Cambiar únicamente el signo del residuo sin actualizar el resto produce errores.

---

### 6.5.7. Diferencia global entre pose y landmark

La diferencia en el marco global es:

```math
d_{ij}
=
l_j-p_i
```

con:

```math
p_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
```

Por componentes:

```math
\Delta x_{ij}
=
l_{x_j}-p_{x_i}
```

```math
\Delta y_{ij}
=
l_{y_j}-p_{y_i}
```

---

### 6.5.8. Distancia predicha

La distancia geométrica es:

```math
\hat r_{ij}
=
\left\|
d_{ij}
\right\|_2
```

Por tanto:

```math
\hat r_{ij}
=
\sqrt{
\Delta x_{ij}^2
+
\Delta y_{ij}^2
}
```

La distancia no depende directamente de la orientación del robot.

---

### 6.5.9. Dirección global hacia el landmark

La dirección global es:

```math
\alpha_{ij}
=
\operatorname{atan2}
\left(
\Delta y_{ij},
\Delta x_{ij}
\right)
```

Este ángulo se mide respecto al eje global.

Todavía no es el rumbo observado por el robot.

---

### 6.5.10. Rumbo predicho

El rumbo relativo se obtiene restando la orientación del robot:

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left(
\alpha_{ij}-\theta_i
\right)
```

Por tanto:

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left[
\operatorname{atan2}
\left(
\Delta y_{ij},
\Delta x_{ij}
\right)
-
\theta_i
\right]
```

---

### 6.5.11. Observación rango-rumbo

La predicción completa es:

```math
\hat z_{ij}
=
\begin{bmatrix}
\hat r_{ij}\\
\hat\beta_{ij}
\end{bmatrix}
```

La medición es:

```math
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
```

con:

```math
e_r
=
\hat r_{ij}-r_{ij}
```

```math
e_\beta
=
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
```

---

### 6.5.12. Interpretación del error de distancia

Si:

```math
e_r>0
```

la distancia predicha es mayor que la medida.

```text
predicción:
landmark más lejos

medición:
landmark más cerca
```

Si:

```math
e_r<0
```

la predicción sitúa el landmark demasiado cerca.

---

### 6.5.13. Interpretación del error angular

Si:

```math
e_\beta>0
```

la dirección predicha queda girada en sentido positivo respecto a la medición.

Si:

```math
e_\beta<0
```

queda girada en sentido negativo.

La interpretación exacta depende de la convención de signos del sistema de coordenadas.

---

### 6.5.14. Normalización angular

La función:

```math
\operatorname{wrap}(\phi)
```

transforma el ángulo al intervalo:

```math
[-\pi,\pi)
```

Una forma habitual es:

```math
\operatorname{wrap}(\phi)
=
(\phi+\pi)
\bmod
2\pi
-
\pi
```

Ejemplo:

```math
\hat\beta=179^\circ
```

```math
\beta=-179^\circ
```

La resta directa produce:

```math
358^\circ
```

pero el error correcto es:

```math
-2^\circ
```

---

### 6.5.15. Ejemplo geométrico sencillo

Supongamos:

```math
x_i
=
\begin{bmatrix}
1\\
2\\
30^\circ
\end{bmatrix}
```

y:

```math
l_j
=
\begin{bmatrix}
5\\
5
\end{bmatrix}
```

La diferencia global es:

```math
d_{ij}
=
\begin{bmatrix}
4\\
3
\end{bmatrix}
```

La distancia predicha es:

```math
\hat r_{ij}
=
\sqrt{4^2+3^2}
=
5\ \text{m}
```

La dirección global es:

```math
\alpha_{ij}
=
\operatorname{atan2}(3,4)
\approx
36.87^\circ
```

El rumbo predicho es:

```math
\hat\beta_{ij}
=
36.87^\circ-30^\circ
=
6.87^\circ
```

---

### 6.5.16. Ejemplo de residuo rango-rumbo

Supongamos que el sensor mide:

```math
z_{ij}
=
\begin{bmatrix}
4.80\ \text{m}\\
8.50^\circ
\end{bmatrix}
```

La predicción anterior era:

```math
\hat z_{ij}
=
\begin{bmatrix}
5.00\ \text{m}\\
6.87^\circ
\end{bmatrix}
```

Entonces:

```math
e_r
=
5.00-4.80
=
0.20\ \text{m}
```

```math
e_\beta
=
6.87^\circ-8.50^\circ
=
-1.63^\circ
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
0.20\ \text{m}\\
-1.63^\circ
\end{bmatrix}
```

---

### 6.5.17. Unidades diferentes

El vector anterior mezcla:

```text
metros

radianes
```

No debe calcularse una norma euclídea directa sin ponderación.

No tendría sentido comparar:

```math
0.20\ \text{m}
```

con:

```math
0.0284\ \text{rad}
```

como si fueran la misma magnitud.

La covarianza resuelve este problema.

---

### 6.5.18. Covarianza de la observación

Para rango-rumbo:

```math
\Sigma_{ij}
=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
```

donde:

- $\sigma_r$ es la desviación típica del rango;
- $\sigma_\beta$ es la desviación típica angular.

La covarianza expresa la incertidumbre del sensor.

---

### 6.5.19. Matriz de información

La matriz de información es:

```math
\Omega_{ij}
=
\Sigma_{ij}^{-1}
```

Si la covarianza es diagonal:

```math
\Omega_{ij}
=
\begin{bmatrix}
1/\sigma_r^2&0\\
0&1/\sigma_\beta^2
\end{bmatrix}
```

Una componente precisa recibe mayor peso.

Una componente incierta recibe menor peso.

---

### 6.5.20. Error de Mahalanobis

El error ponderado es:

```math
s_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
```

Con covarianza diagonal:

```math
s_{ij}
=
\frac{e_r^2}{\sigma_r^2}
+
\frac{e_\beta^2}{\sigma_\beta^2}
```

Esta expresión compara cada componente con su propia escala de incertidumbre.

---

### 6.5.21. Coste de la observación

La contribución cuadrática puede definirse como:

```math
F_{ij}
=
\frac{1}{2}
e_{ij}^T
\Omega_{ij}
e_{ij}
```

El coste total incluye todas las observaciones:

```math
F_{\mathrm{landmarks}}
=
\sum_{(i,j)\in E_{\mathrm{obs}}}
F_{ij}
```

---

### 6.5.22. Observación cartesiana local

Un sensor también puede proporcionar:

```math
z_{ij}^{\mathrm{cart}}
=
\begin{bmatrix}
z_x\\
z_y
\end{bmatrix}
```

La predicción es:

```math
\hat z_{ij}^{\mathrm{cart}}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
```

El residuo es:

```math
e_{ij}^{\mathrm{cart}}
=
\hat z_{ij}^{\mathrm{cart}}
-
z_{ij}^{\mathrm{cart}}
```

---

### 6.5.23. Rotación del marco global al local

La matriz global del robot es:

```math
R(\theta_i)
=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
```

Para transformar un vector global al marco del robot se utiliza:

```math
R(\theta_i)^T
```

Por tanto:

```math
\begin{bmatrix}
\hat z_x\\
\hat z_y
\end{bmatrix}
=
R(\theta_i)^T
\begin{bmatrix}
\Delta x\\
\Delta y
\end{bmatrix}
```

---

### 6.5.24. Conversión entre cartesiano y rango-rumbo

Desde coordenadas locales:

```math
z_x
```

y:

```math
z_y
```

se obtiene:

```math
r
=
\sqrt{z_x^2+z_y^2}
```

```math
\beta
=
\operatorname{atan2}(z_y,z_x)
```

En sentido inverso:

```math
z_x
=
r\cos\beta
```

```math
z_y
=
r\sin\beta
```

---

### 6.5.25. Comparación de modelos de observación

| Modelo | Medición | Dimensión | Ventaja principal |
|---|---|---:|---|
| Rango | \(r\) | 1 | Modelo sencillo |
| Rumbo | \(\beta\) | 1 | Dirección sin distancia |
| Rango-rumbo | \((r,\beta)\) | 2 | Interpretación geométrica directa |
| Cartesiano local | \((z_x,z_y)\) | 2 | Residuo euclídeo local |
| Píxel | \((u,v)\) | 2 | Modelo natural de cámara |
| Pose relativa | \(SE(2)\) o \(SE(3)\) | 3 o 6 | Landmarks orientados |

El modelo debe corresponder al sensor real.

---

### 6.5.26. Marco del robot y marco del sensor

El sensor puede no coincidir con el origen del robot.

Se necesita una transformación extrínseca:

```math
T_{RS}
```

donde:

- $R$ representa el marco del robot;
- $S$ representa el marco del sensor.

La predicción correcta debe incluir esa transformación.

---

### 6.5.27. Extrínseca del sensor

Si la pose global del robot es:

```math
T_{WR}
```

y la transformación robot-sensor es:

```math
T_{RS}
```

la pose global del sensor es:

```math
T_{WS}
=
T_{WR}T_{RS}
```

El landmark debe transformarse al marco del sensor mediante:

```math
p_S
=
T_{SW}p_W
```

Ignorar la extrínseca introduce un error sistemático.

---

### 6.5.28. Error de calibración

Una calibración extrínseca incorrecta puede producir:

- sesgo en distancia;
- sesgo angular;
- errores dependientes de la orientación;
- residuos coherentes en muchas observaciones;
- deformación del mapa.

La optimización puede intentar compensar el error moviendo poses y landmarks, aunque el problema real esté en la calibración.

---

### 6.5.29. Calibración como variable

En algunos problemas, los parámetros de calibración también pueden optimizarse.

El estado puede ampliarse:

```math
Y
=
\begin{bmatrix}
X\\
L\\
C
\end{bmatrix}
```

donde:

```math
C
```

contiene parámetros intrínsecos o extrínsecos.

La observación pasa a ser:

```math
\hat z_{ij}
=
h(x_i,l_j,C)
```

---

### 6.5.30. Jacobiano de la observación

La linealización es:

```math
e_{ij}
\left(
x_i\oplus\Delta x_i,
l_j+\Delta l_j
\right)
\approx
e_{ij}
+
A_{ij}\Delta x_i
+
B_{ij}\Delta l_j
```

donde:

```math
A_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta x_i}
```

```math
B_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta l_j}
```

---

### 6.5.31. Jacobiano del rango

Sea:

```math
q
=
\Delta x^2+\Delta y^2
```

y:

```math
\hat r
=
\sqrt q
```

Las derivadas respecto al landmark son:

```math
\frac{\partial\hat r}
{\partial l_x}
=
\frac{\Delta x}{\hat r}
```

```math
\frac{\partial\hat r}
{\partial l_y}
=
\frac{\Delta y}{\hat r}
```

Respecto a la posición de la pose cambian de signo.

---

### 6.5.32. Jacobiano del rumbo

La dirección global es:

```math
\alpha
=
\operatorname{atan2}(\Delta y,\Delta x)
```

Sus derivadas son:

```math
\frac{\partial\alpha}
{\partial\Delta x}
=
-\frac{\Delta y}{q}
```

```math
\frac{\partial\alpha}
{\partial\Delta y}
=
\frac{\Delta x}{q}
```

Como:

```math
\hat\beta
=
\alpha-\theta
```

se cumple:

```math
\frac{\partial\hat\beta}
{\partial\theta}
=
-1
```

---

### 6.5.33. Jacobiano completo rango-rumbo

Con el orden:

```math
x_i=
\begin{bmatrix}
p_x&p_y&\theta
\end{bmatrix}^T
```

el jacobiano de la predicción respecto a la pose es:

```math
\frac{\partial h}{\partial x_i}
=
\begin{bmatrix}
-\Delta x/\hat r&
-\Delta y/\hat r&
0
\\
\Delta y/q&
-\Delta x/q&
-1
\end{bmatrix}
```

Respecto al landmark:

```math
\frac{\partial h}{\partial l_j}
=
\begin{bmatrix}
\Delta x/\hat r&
\Delta y/\hat r
\\
-\Delta y/q&
\Delta x/q
\end{bmatrix}
```

El signo final depende de la convención utilizada para el residuo.

---

### 6.5.34. Sensibilidad cerca del robot

Cuando:

```math
\hat r\rightarrow0
```

aparecen divisiones por:

```math
\hat r
```

y:

```math
q
```

El rumbo deja de estar bien definido si el landmark coincide con la pose.

Por ello suele imponerse un alcance mínimo.

---

### 6.5.35. Sensibilidad angular a larga distancia

Un pequeño error angular puede desplazar mucho la predicción cartesiana de un landmark lejano.

Aproximadamente:

```math
\Delta s
\approx
r\Delta\theta
```

Con:

```math
r=10\ \text{m}
```

y:

```math
\Delta\theta=1^\circ
\approx0.01745\ \text{rad}
```

el desplazamiento lateral aproximado es:

```math
0.1745\ \text{m}
```

---

### 6.5.36. Landmark conocido

Si el landmark es conocido:

```math
l_j
=
l_j^{\mathrm{fijo}}
```

el factor solo optimiza la pose.

El jacobiano global contiene un bloque asociado a:

```math
x_i
```

pero no columnas para:

```math
l_j
```

La observación aporta información absoluta sobre la pose.

---

### 6.5.37. Landmark desconocido

Si el landmark es una variable, el factor modifica:

```text
la pose

y

la posición del landmark
```

El mismo residuo puede reducirse:

- moviendo la pose;
- moviendo el landmark;
- moviendo ambos;
- ajustando otras variables conectadas.

La solución depende de todas las restricciones del grafo.

---

### 6.5.38. Varias observaciones del mismo landmark

Supongamos:

```text
x1 ─ l0

x2 ─ l0

x3 ─ l0
```

El landmark debe explicar simultáneamente tres observaciones.

La solución no se ajusta a una única medición.

Busca un equilibrio según:

- geometría;
- incertidumbre;
- odometría;
- priors;
- robustez.

---

### 6.5.39. Asociación de datos incorrecta

Si una observación se conecta al landmark equivocado:

```math
z_{ij}
\rightarrow
l_k
```

con:

```math
k\neq j
```

el residuo puede ser muy grande.

Una asociación falsa puede mover:

- una pose;
- un landmark;
- varias poses conectadas;
- gran parte del mapa.

---

### 6.5.40. Funciones robustas

Una pérdida robusta sustituye el coste cuadrático:

```math
\frac{1}{2}s
```

por:

```math
\rho(s)
```

donde:

```math
s
=
e^T\Omega e
```

El objetivo es reducir la influencia de residuos extremos sin ignorar las observaciones coherentes.

---

### 6.5.41. Kernel de Huber

Para un umbral:

```math
\delta
```

el coste de Huber puede escribirse como:

```math
\rho(s)
=
\begin{cases}
\frac{1}{2}s,
&
\sqrt{s}\le\delta
\\
\delta\sqrt{s}
-
\frac{1}{2}\delta^2,
&
\sqrt{s}>\delta
\end{cases}
```

Los residuos pequeños conservan comportamiento cuadrático.

Los grandes crecen de forma aproximadamente lineal.

---

### 6.5.42. Error de reproyección visual

En una cámara, el landmark 3D se proyecta a píxel:

```math
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
```

La medición es:

```math
z_{ij}
=
\begin{bmatrix}
u_{ij}\\
v_{ij}
\end{bmatrix}
```

El residuo es:

```math
e_{ij}^{\mathrm{repr}}
=
\hat z_{ij}
-
z_{ij}
```

La idea es la misma:

```text
predicción geométrica

menos

medición sensorial
```

---

### 6.5.43. Relación con bundle adjustment

En *bundle adjustment* se optimizan:

```text
poses de cámara

puntos 3D

a veces calibración
```

El coste principal es la suma de errores de reproyección:

```math
F
=
\sum_{i,j}
e_{ij}^{T}
\Omega_{ij}
e_{ij}
```

Por tanto, el error pose-landmark es una pieza fundamental del SLAM visual.

---

### 6.5.44. Errores comunes

#### Restar ángulos sin normalizar

Puede aparecer un residuo cercano a \(2\pi\) cuando el error real es pequeño.

#### Mezclar grados y radianes

Las funciones trigonométricas suelen trabajar en radianes.

#### Comparar magnitudes en marcos diferentes

La medición y la predicción deben estar en el mismo marco.

#### Ignorar la extrínseca del sensor

El sensor puede estar desplazado y rotado respecto al robot.

#### Invertir el sentido de la transformación

Transformar mundo a sensor no es lo mismo que sensor a mundo.

#### Utilizar una convención de residuo inconsistente

Cambiar el signo exige cambiar los jacobianos.

#### Calcular una norma sin covarianza

Metros y radianes no son directamente comparables.

#### Utilizar una covarianza arbitraria

El peso debe reflejar el sensor.

#### Fijar una incertidumbre angular en grados dentro de una matriz esperada en radianes

El resultado puede quedar escalado incorrectamente.

#### Olvidar la correlación entre componentes

Algunos sensores producen covarianzas no diagonales.

#### No comprobar valores finitos

Una división por rango cero puede generar valores inválidos.

#### No imponer alcance mínimo

El rumbo es inestable cerca de distancia cero.

#### No comprobar campo de visión

Una observación geométricamente imposible no debería aceptarse.

#### Confundir posición global y posición local

El landmark global debe transformarse al marco del sensor.

#### Reutilizar una medición con el landmark equivocado

La asociación de datos forma parte del problema.

#### Optimizar un landmark conocido

Una referencia fija no debe recibir incrementos.

#### Mantener fijo un landmark desconocido

Se impide que el mapa se corrija.

#### No aplicar robustez

Un outlier puede dominar el coste.

#### Utilizar un kernel robusto como sustituto de la asociación

La robustez ayuda, pero no reemplaza la verificación.

#### No validar jacobianos

Un pequeño error de signo puede impedir la convergencia.

#### No separar error geométrico y coste ponderado

Un residuo pequeño puede ser importante si la medición es muy precisa.

#### Ignorar la calibración

Un patrón sistemático de residuos puede proceder del sensor, no del mapa.

#### Comparar solo el coste total

También deben observarse los componentes de distancia y ángulo.

#### No conservar medición, predicción y residuo por separado

La depuración se vuelve mucho más difícil.

---

### 6.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_error_pose_landmark.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/05_error_pose_landmark.py)

El script construye el grafo mínimo:

```text
x0 ───────── l0
   observación
    rango-rumbo
```

El ejemplo contiene:

```text
1 pose

1 landmark

1 factor pose-landmark

1 extrínseca robot-sensor

1 medición rango-rumbo

1 predicción

1 residuo

1 covarianza

1 matriz de información

1 kernel robusto de Huber
```

La pose es:

```math
x_0=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
```

El landmark es:

```math
l_0=
\begin{bmatrix}
l_x\\
l_y
\end{bmatrix}
```

La observación es:

```math
z=
\begin{bmatrix}
r\\
\beta
\end{bmatrix}
```

La predicción se calcula mediante:

```math
\hat z=h(x_0,l_0)
```

y el residuo utiliza:

```math
e=\hat z-z
```

Los parámetros deterministas son:

```python
LANDMARK_REAL = np.array([5.00, 4.20], dtype=float)
LANDMARK_ESTIMADO_INICIAL = np.array([4.72, 4.48], dtype=float)

# Transformación rígida desde el marco del robot al marco del sensor.
EXTRINSECA_SENSOR_REAL = np.array(
    [0.28, 0.06, np.deg2rad(5.0)],
    dtype=float,
)
EXTRINSECA_SENSOR_ERRONEA = np.array(
    [0.36, -0.02, np.deg2rad(8.0)],
    dtype=float,
)

RUIDO_MEDICION = np.array(
    [-0.065, np.deg2rad(1.25)],
    dtype=float,
)
SIGMAS_OBSERVACION = np.array(
    [0.12, np.deg2rad(2.20)],
    dtype=float,
)

DELTA_HUBER = 2.50
EPSILON_JACOBIANO = 1e-7
LAMBDA_INICIAL = 1e-3
MAX_ITERACIONES = 30
TOLERANCIA_INCREMENTO = 1e-11
TOLERANCIA_COSTE = 1e-13


```

No se utilizan números aleatorios.

---

#### Modelo matemático

La pose global del sensor es:

```math
T_{WS}=T_{WR}T_{RS}
```

El landmark se expresa en el marco del sensor:

```math
p_S=R_S^T(l-p_S^W)
```

Si:

```math
p_S=
\begin{bmatrix}
x_S\\
y_S
\end{bmatrix}
```

la predicción es:

```math
\hat r=\sqrt{x_S^2+y_S^2}
```

```math
\hat\beta=\operatorname{atan2}(y_S,x_S)
```

El residuo angular se normaliza al intervalo:

```math
[-\pi,\pi)
```

---

### 6.5.45.1. Validación, transformaciones y marcos

Estas funciones fijan las convenciones geométricas y permiten transformar poses y puntos entre el mundo, el robot y el sensor.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validación de la pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validación del landmark

Valida un landmark puntual 2D.

```python
def validar_landmark(landmark, nombre="landmark"):
    """Valida un landmark puntual 2D."""

    landmark = np.asarray(landmark, dtype=float)
    if landmark.shape != (2,):
        raise ValueError(f"{nombre} debe contener dos componentes.")
    if not np.all(np.isfinite(landmark)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    return landmark.copy()
```

#### Validación de la medición rango-rumbo

Valida una observación (rango, rumbo).

```python
def validar_medicion_rango_rumbo(medicion, nombre="medición"):
    """Valida una observación (rango, rumbo)."""

    medicion = np.asarray(medicion, dtype=float)
    if medicion.shape != (2,):
        raise ValueError(f"{nombre} debe contener rango y rumbo.")
    if not np.all(np.isfinite(medicion)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    if medicion[0] <= 0.0:
        raise ValueError(f"El rango de {nombre} debe ser positivo.")

    resultado = medicion.copy()
    resultado[1] = normalizar_angulo(resultado[1])
    return resultado
```

#### Matriz de rotación 2D

Crea una matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Crea una matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Conversión de pose a matriz de $SE(2)$

Convierte una pose 2D en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en una pose.

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

#### Composición de poses

Calcula pose_a ⊕ pose_b.

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

#### Inversión de una pose

Calcula la transformación inversa de una pose.

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

#### Transformación global a local

Expresa un punto global en el sistema local de una pose.

```python
def transformar_punto_global_a_local(pose_marco, punto_global):
    """Expresa un punto global en el sistema local de una pose."""

    pose_marco = validar_pose(pose_marco, "pose del marco")
    punto_global = validar_landmark(punto_global, "punto global")
    return rotacion_2d(pose_marco[2]).T @ (punto_global - pose_marco[:2])
```

#### Transformación local a global

Expresa un punto local en el sistema global.

```python
def transformar_punto_local_a_global(pose_marco, punto_local):
    """Expresa un punto local en el sistema global."""

    pose_marco = validar_pose(pose_marco, "pose del marco")
    punto_local = validar_landmark(punto_local, "punto local")
    return pose_marco[:2] + rotacion_2d(pose_marco[2]) @ punto_local
```

#### Pose global del sensor

Calcula la pose global del sensor T_WS = T_WR T_RS.

```python
def calcular_pose_sensor(pose_robot, extrinseca_sensor=EXTRINSECA_SENSOR_REAL):
    """Calcula la pose global del sensor T_WS = T_WR T_RS."""

    return componer_poses_se2(
        validar_pose(pose_robot, "pose del robot"),
        validar_pose(extrinseca_sensor, "extrínseca del sensor"),
    )
```

#### Conversión rango-rumbo a cartesiano

Convierte (rango, rumbo) en coordenadas cartesianas locales.

```python
def rango_rumbo_a_cartesiano(medicion):
    """Convierte (rango, rumbo) en coordenadas cartesianas locales."""

    rango, rumbo = validar_medicion_rango_rumbo(medicion)
    return np.array(
        [rango * np.cos(rumbo), rango * np.sin(rumbo)],
        dtype=float,
    )
```

#### Conversión cartesiano a rango-rumbo

Convierte un vector local 2D en (rango, rumbo).

```python
def cartesiano_a_rango_rumbo(vector_local):
    """Convierte un vector local 2D en (rango, rumbo)."""

    vector_local = validar_landmark(vector_local, "vector local")
    rango = float(np.linalg.norm(vector_local))
    if rango <= 1e-12:
        raise ValueError("El rumbo no está definido para rango cero.")
    rumbo = normalizar_angulo(np.arctan2(vector_local[1], vector_local[0]))
    return np.array([rango, rumbo], dtype=float)
```

### 6.5.45.2. Medición, predicción y residuo

Este bloque crea la medición fija y calcula la predicción, el error de rango, el error angular y el residuo cartesiano.

#### Diferencia global sensor-landmark

Calcula la diferencia global entre el sensor y el landmark.

```python
def calcular_delta_global(pose_sensor, landmark):
    """Calcula la diferencia global entre el sensor y el landmark."""

    pose_sensor = validar_pose(pose_sensor, "pose del sensor")
    landmark = validar_landmark(landmark)
    return landmark - pose_sensor[:2]
```

#### Predicción cartesiana

Predice la posición local cartesiana del landmark.

```python
def predecir_observacion_cartesiana(
    pose_robot,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Predice la posición local cartesiana del landmark."""

    pose_sensor = calcular_pose_sensor(pose_robot, extrinseca_sensor)
    return transformar_punto_global_a_local(pose_sensor, landmark)
```

#### Predicción rango-rumbo

Predice rango y rumbo del landmark desde el sensor.

```python
def predecir_observacion_rango_rumbo(
    pose_robot,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Predice rango y rumbo del landmark desde el sensor."""

    local = predecir_observacion_cartesiana(
        pose_robot,
        landmark,
        extrinseca_sensor,
    )
    return cartesiano_a_rango_rumbo(local)
```

#### Creación de la medición

Crea una medición fija desde la geometría real y ruido determinista.

```python
def crear_medicion_rango_rumbo():
    """Crea una medición fija desde la geometría real y ruido determinista."""

    ideal = predecir_observacion_rango_rumbo(
        POSE_REAL,
        LANDMARK_REAL,
        EXTRINSECA_SENSOR_REAL,
    )
    medida = ideal + RUIDO_MEDICION
    medida[1] = normalizar_angulo(medida[1])
    return {
        "ideal": validar_medicion_rango_rumbo(ideal, "medición ideal"),
        "measured": validar_medicion_rango_rumbo(medida, "medición medida"),
        "noise": RUIDO_MEDICION.copy(),
    }
```

#### Residuo rango-rumbo

Calcula e = predicción - medición con rumbo normalizado.

```python
def calcular_residuo_rango_rumbo(medicion, prediccion):
    """Calcula e = predicción - medición con rumbo normalizado."""

    medicion = validar_medicion_rango_rumbo(medicion, "medición")
    prediccion = validar_medicion_rango_rumbo(prediccion, "predicción")
    return np.array(
        [
            prediccion[0] - medicion[0],
            normalizar_angulo(prediccion[1] - medicion[1]),
        ],
        dtype=float,
    )
```

#### Residuo cartesiano

Compara los vectores cartesianos de medida y predicción.

```python
def calcular_residuo_cartesiano(medicion, prediccion):
    """Compara los vectores cartesianos de medida y predicción."""

    medicion_cartesiana = rango_rumbo_a_cartesiano(medicion)
    prediccion_cartesiana = rango_rumbo_a_cartesiano(prediccion)
    return prediccion_cartesiana - medicion_cartesiana
```

#### Evaluación geométrica completa

Calcula geometría, predicción y residuos de una observación.

```python
def evaluar_observacion(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula geometría, predicción y residuos de una observación."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    medicion = validar_medicion_rango_rumbo(medicion)
    pose_sensor = calcular_pose_sensor(pose, extrinseca_sensor)
    delta_global = calcular_delta_global(pose_sensor, landmark)
    prediccion_cartesiana = transformar_punto_global_a_local(
        pose_sensor,
        landmark,
    )
    prediccion = cartesiano_a_rango_rumbo(prediccion_cartesiana)
    residuo = calcular_residuo_rango_rumbo(medicion, prediccion)
    residuo_cartesiano = calcular_residuo_cartesiano(medicion, prediccion)
    extremo_medido_global = transformar_punto_local_a_global(
        pose_sensor,
        rango_rumbo_a_cartesiano(medicion),
    )

    return {
        "pose": pose.copy(),
        "sensor_pose": pose_sensor,
        "landmark": landmark.copy(),
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "delta_global": delta_global,
        "measurement_cartesian": rango_rumbo_a_cartesiano(medicion),
        "prediction_cartesian": prediccion_cartesiana,
        "measurement_endpoint_global": extremo_medido_global,
        "residual": residuo,
        "raw_angular_error": float(prediccion[1] - medicion[1]),
        "range_error": float(residuo[0]),
        "bearing_error": float(residuo[1]),
        "cartesian_residual": residuo_cartesiano,
        "cartesian_residual_norm": float(np.linalg.norm(residuo_cartesiano)),
    }
```

### 6.5.45.3. Incertidumbre, información y robustez

La incertidumbre permite combinar metros y radianes mediante:

```math
\Sigma=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
```

```math
\Omega=\Sigma^{-1}
```

```math
s=e^T\Omega e
```

#### Covarianza de la observación

Crea la covarianza diagonal de rango y rumbo.

```python
def crear_covarianza_observacion(sigmas=SIGMAS_OBSERVACION):
    """Crea la covarianza diagonal de rango y rumbo."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (2,):
        raise ValueError("Se esperan dos desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Matriz de información

Valida e invierte una covarianza definida positiva.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (2, 2):
        raise ValueError("La covarianza debe tener forma 2x2.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Contribuciones de Mahalanobis

Calcula la contribución de rango y rumbo para Ω diagonal.

```python
def calcular_contribuciones_mahalanobis(residuo, informacion):
    """Calcula la contribución de rango y rumbo para Ω diagonal."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (2,) or informacion.shape != (2, 2):
        raise ValueError("Dimensiones incompatibles.")
    if not np.allclose(informacion, np.diag(np.diag(informacion)), atol=1e-12):
        raise ValueError("La descomposición requiere información diagonal.")
    return residuo**2 * np.diag(informacion)
```

#### Error de Mahalanobis

Calcula s = eᵀΩe.

```python
def calcular_error_mahalanobis(residuo, informacion):
    """Calcula s = eᵀΩe."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (2,) or informacion.shape != (2, 2):
        raise ValueError("Dimensiones incompatibles.")
    return float(residuo.T @ informacion @ residuo)
```

#### Coste cuadrático

Calcula F = 1/2 eᵀΩe.

```python
def calcular_coste_cuadratico(residuo, informacion):
    """Calcula F = 1/2 eᵀΩe."""

    return 0.5 * calcular_error_mahalanobis(residuo, informacion)
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber sobre la norma de Mahalanobis.

```python
def calcular_peso_huber(residuo, informacion, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber sobre la norma de Mahalanobis."""

    delta = float(delta)
    if not np.isfinite(delta) or delta <= 0.0:
        raise ValueError("El umbral de Huber debe ser positivo.")
    raiz = np.sqrt(max(calcular_error_mahalanobis(residuo, informacion), 0.0))
    if raiz <= delta or raiz <= 1e-15:
        return 1.0
    return float(delta / raiz)
```

#### Coste robusto de Huber

Calcula la pérdida de Huber para el residuo ponderado.

```python
def calcular_coste_huber(residuo, informacion, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber para el residuo ponderado."""

    delta = float(delta)
    raiz = np.sqrt(max(calcular_error_mahalanobis(residuo, informacion), 0.0))
    if raiz <= delta:
        return 0.5 * raiz**2
    return float(delta * raiz - 0.5 * delta**2)
```

#### Incorporación de incertidumbre y costes

Añade métricas ponderadas a una evaluación geométrica.

```python
def completar_costes(evaluacion, informacion):
    """Añade métricas ponderadas a una evaluación geométrica."""

    resultado = dict(evaluacion)
    residuo = resultado["residual"]
    resultado["information"] = np.asarray(informacion, dtype=float).copy()
    resultado["mahalanobis"] = calcular_error_mahalanobis(
        residuo,
        informacion,
    )
    resultado["quadratic_cost"] = calcular_coste_cuadratico(
        residuo,
        informacion,
    )
    resultado["huber_weight"] = calcular_peso_huber(
        residuo,
        informacion,
    )
    resultado["huber_cost"] = calcular_coste_huber(
        residuo,
        informacion,
    )
    resultado["contributions"] = calcular_contribuciones_mahalanobis(
        residuo,
        informacion,
    )
    return resultado
```

### 6.5.45.4. Jacobianos, linealización y observabilidad

La observación depende de cinco variables cuando se consideran simultáneamente pose y landmark:

```math
J=
\begin{bmatrix}
J_x&J_l
\end{bmatrix}
\in\mathbb{R}^{2\times5}
```

#### Jacobiano analítico respecto a la pose

Calcula ∂h/∂pose para una observación rango-rumbo.

```python
def calcular_jacobiano_pose_analitico(
    pose,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula ∂h/∂pose para una observación rango-rumbo."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    extrinseca_sensor = validar_pose(extrinseca_sensor, "extrínseca")

    theta = pose[2]
    tx, ty, phi = extrinseca_sensor
    c = np.cos(theta)
    s = np.sin(theta)

    sensor_x = pose[0] + c * tx - s * ty
    sensor_y = pose[1] + s * tx + c * ty
    sensor_theta = normalizar_angulo(theta + phi)

    dx = landmark[0] - sensor_x
    dy = landmark[1] - sensor_y
    q = dx**2 + dy**2
    rango = np.sqrt(q)
    if rango <= 1e-12:
        raise ValueError("El jacobiano no está definido para rango cero.")

    dsx_dtheta = -s * tx - c * ty
    dsy_dtheta = c * tx - s * ty
    ddx_dtheta = -dsx_dtheta
    ddy_dtheta = -dsy_dtheta

    dr_dtheta = (dx * ddx_dtheta + dy * ddy_dtheta) / rango
    db_dtheta = (
        -dy * ddx_dtheta + dx * ddy_dtheta
    ) / q - 1.0

    return np.array(
        [
            [-dx / rango, -dy / rango, dr_dtheta],
            [dy / q, -dx / q, db_dtheta],
        ],
        dtype=float,
    )
```

#### Jacobiano analítico respecto al landmark

Calcula ∂h/∂landmark para una observación rango-rumbo.

```python
def calcular_jacobiano_landmark_analitico(
    pose,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula ∂h/∂landmark para una observación rango-rumbo."""

    pose_sensor = calcular_pose_sensor(pose, extrinseca_sensor)
    dx, dy = calcular_delta_global(pose_sensor, landmark)
    q = dx**2 + dy**2
    rango = np.sqrt(q)
    if rango <= 1e-12:
        raise ValueError("El jacobiano no está definido para rango cero.")

    return np.array(
        [
            [dx / rango, dy / rango],
            [-dy / q, dx / q],
        ],
        dtype=float,
    )
```

#### Jacobianos numéricos

Calcula jacobianos del residuo mediante diferencias centrales.

```python
def calcular_jacobianos_numericos(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula jacobianos del residuo mediante diferencias centrales."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    medicion = validar_medicion_rango_rumbo(medicion)
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("El epsilon debe ser positivo.")

    jac_pose = np.zeros((2, 3), dtype=float)
    jac_landmark = np.zeros((2, 2), dtype=float)

    for columna in range(3):
        delta = np.zeros(3, dtype=float)
        delta[columna] = epsilon
        pose_mas = pose + delta
        pose_menos = pose - delta
        pose_mas[2] = normalizar_angulo(pose_mas[2])
        pose_menos[2] = normalizar_angulo(pose_menos[2])
        e_mas = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose_mas,
                landmark,
                extrinseca_sensor,
            ),
        )
        e_menos = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose_menos,
                landmark,
                extrinseca_sensor,
            ),
        )
        diferencia = e_mas - e_menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_pose[:, columna] = diferencia / (2.0 * epsilon)

    for columna in range(2):
        delta = np.zeros(2, dtype=float)
        delta[columna] = epsilon
        e_mas = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose,
                landmark + delta,
                extrinseca_sensor,
            ),
        )
        e_menos = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose,
                landmark - delta,
                extrinseca_sensor,
            ),
        )
        diferencia = e_mas - e_menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_landmark[:, columna] = diferencia / (2.0 * epsilon)

    return {
        "pose": jac_pose,
        "landmark": jac_landmark,
        "joint": np.hstack((jac_pose, jac_landmark)),
    }
```

#### Comparación de jacobianos

Compara jacobianos analíticos y numéricos.

```python
def comparar_jacobianos(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Compara jacobianos analíticos y numéricos."""

    analitico_pose = calcular_jacobiano_pose_analitico(
        pose,
        landmark,
        extrinseca_sensor,
    )
    analitico_landmark = calcular_jacobiano_landmark_analitico(
        pose,
        landmark,
        extrinseca_sensor,
    )
    numericos = calcular_jacobianos_numericos(
        pose,
        landmark,
        medicion,
        extrinseca_sensor,
    )
    return {
        "analytic_pose": analitico_pose,
        "numeric_pose": numericos["pose"],
        "analytic_landmark": analitico_landmark,
        "numeric_landmark": numericos["landmark"],
        "analytic_joint": np.hstack((analitico_pose, analitico_landmark)),
        "numeric_joint": numericos["joint"],
        "pose_max_error": float(
            np.max(np.abs(analitico_pose - numericos["pose"]))
        ),
        "landmark_max_error": float(
            np.max(np.abs(analitico_landmark - numericos["landmark"]))
        ),
    }
```

#### Observabilidad local

Calcula rango y nulidad para distintos conjuntos de variables.

```python
def analizar_observabilidad_local(jacobiano_conjunto):
    """Calcula rango y nulidad para distintos conjuntos de variables."""

    jacobiano_conjunto = np.asarray(jacobiano_conjunto, dtype=float)
    if jacobiano_conjunto.ndim != 2:
        raise ValueError("El jacobiano debe ser una matriz.")
    rango = int(np.linalg.matrix_rank(jacobiano_conjunto, tol=1e-9))
    return {
        "shape": jacobiano_conjunto.shape,
        "rank": rango,
        "nullity": jacobiano_conjunto.shape[1] - rango,
    }
```

#### Comprobación de la linealización

Compara el residuo real perturbado con su aproximación lineal.

```python
def comprobar_linealizacion(
    pose,
    landmark,
    medicion,
    jacobiano_conjunto,
    incremento,
):
    """Compara el residuo real perturbado con su aproximación lineal."""

    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (5,):
        raise ValueError("El incremento conjunto debe tener cinco componentes.")

    evaluacion = evaluar_observacion(pose, landmark, medicion)
    prediccion_lineal = evaluacion["residual"] + jacobiano_conjunto @ incremento

    pose_nueva = validar_pose(pose + incremento[:3])
    landmark_nuevo = validar_landmark(landmark + incremento[3:])
    residual_real = evaluar_observacion(
        pose_nueva,
        landmark_nuevo,
        medicion,
    )["residual"]
    diferencia = residual_real - prediccion_lineal
    diferencia[1] = normalizar_angulo(diferencia[1])

    return {
        "increment": incremento.copy(),
        "linear_residual": prediccion_lineal,
        "true_residual": residual_real,
        "difference": diferencia,
        "error_norm": float(np.linalg.norm(diferencia)),
    }
```

### 6.5.45.5. Grafo y optimización

La optimización didáctica mantiene fija la pose y corrige únicamente el landmark mediante Levenberg-Marquardt.

#### Creación del grafo pose-landmark

Crea un grafo mínimo con una pose, un landmark y una observación.

```python
def crear_grafo_error_pose_landmark(medicion, covarianza, informacion):
    """Crea un grafo mínimo con una pose, un landmark y una observación."""

    medicion = validar_medicion_rango_rumbo(medicion)
    graph = nx.Graph()
    graph.graph.update(
        {
            "name": "Error de observación pose-landmark",
            "convention": "residual = prediction - measurement",
            "sensor_model": "range_bearing_2d",
            "extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        }
    )
    graph.add_node(
        "x0",
        node_type="pose",
        dimension=3,
        true_value=POSE_REAL.copy(),
        initial_estimate=POSE_ESTIMADA_INICIAL.copy(),
        estimate=POSE_ESTIMADA_INICIAL.copy(),
    )
    graph.add_node(
        "l0",
        node_type="landmark",
        dimension=2,
        true_value=LANDMARK_REAL.copy(),
        initial_estimate=LANDMARK_ESTIMADO_INICIAL.copy(),
        estimate=LANDMARK_ESTIMADO_INICIAL.copy(),
    )
    graph.add_edge(
        "x0",
        "l0",
        factor_name="obs_x0_l0",
        factor_type="range_bearing_observation",
        variables=("x0", "l0"),
        measurement=medicion.copy(),
        covariance=np.asarray(covarianza, dtype=float).copy(),
        information=np.asarray(informacion, dtype=float).copy(),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER},
        sensor_extrinsic=EXTRINSECA_SENSOR_REAL.copy(),
    )
    return graph
```

#### Incremento LM del landmark

Resuelve un paso LM para el landmark manteniendo fija la pose.

```python
def calcular_incremento_landmark_lm(
    jacobiano_landmark,
    residuo,
    informacion,
    damping,
):
    """Resuelve un paso LM para el landmark manteniendo fija la pose."""

    jacobiano_landmark = np.asarray(jacobiano_landmark, dtype=float)
    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    damping = float(damping)

    hessiana = jacobiano_landmark.T @ informacion @ jacobiano_landmark
    gradiente = jacobiano_landmark.T @ informacion @ residuo
    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)
    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]
    return {
        "increment": incremento,
        "hessian": hessiana,
        "gradient": gradiente,
        "damped_system": sistema,
    }
```

#### Optimización del landmark con pose fija

Optimiza el landmark con una pose fija mediante Levenberg-Marquardt.

```python
def optimizar_landmark_pose_fija(
    pose,
    landmark_inicial,
    medicion,
    informacion,
    max_iteraciones=MAX_ITERACIONES,
):
    """Optimiza el landmark con una pose fija mediante Levenberg-Marquardt."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark_inicial)
    medicion = validar_medicion_rango_rumbo(medicion)
    damping = LAMBDA_INICIAL
    historial = []
    convergencia = False

    for iteracion in range(int(max_iteraciones)):
        evaluacion = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        coste_antes = evaluacion["quadratic_cost"]
        jacobiano = calcular_jacobiano_landmark_analitico(pose, landmark)
        aceptado = False
        mejor = None

        for intento in range(12):
            paso = calcular_incremento_landmark_lm(
                jacobiano,
                evaluacion["residual"],
                informacion,
                damping,
            )
            candidato = validar_landmark(landmark + paso["increment"])
            evaluacion_candidata = completar_costes(
                evaluar_observacion(pose, candidato, medicion),
                informacion,
            )
            coste_candidato = evaluacion_candidata["quadratic_cost"]
            mejor = {
                "iteration": iteracion,
                "attempt": intento,
                "landmark_before": landmark.copy(),
                "landmark_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": float(np.linalg.norm(paso["increment"])),
                "residual_before": evaluacion["residual"].copy(),
                "residual_candidate": evaluacion_candidata["residual"].copy(),
                "accepted": coste_candidato < coste_antes,
                "hessian": paso["hessian"].copy(),
                "gradient": paso["gradient"].copy(),
            }
            if coste_candidato < coste_antes:
                landmark = candidato
                damping = max(damping * 0.30, 1e-12)
                aceptado = True
                break
            damping = min(damping * 10.0, 1e12)

        if mejor is None:
            raise RuntimeError("No se evaluó ningún intento LM.")

        evaluacion_despues = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        mejor.update(
            {
                "landmark_after": landmark.copy(),
                "cost_after": evaluacion_despues["quadratic_cost"],
                "range_error_after": evaluacion_despues["range_error"],
                "bearing_error_after": evaluacion_despues["bearing_error"],
                "accepted": aceptado,
                "damping_after": damping,
            }
        )
        historial.append(mejor)

        if not aceptado:
            break
        if mejor["step_norm"] < TOLERANCIA_INCREMENTO:
            convergencia = True
            break
        if abs(coste_antes - evaluacion_despues["quadratic_cost"]) < TOLERANCIA_COSTE:
            convergencia = True
            break

    return {
        "initial_landmark": validar_landmark(landmark_inicial),
        "optimized_landmark": landmark.copy(),
        "history": historial,
        "iterations": len(historial),
        "converged": convergencia,
        "initial_evaluation": completar_costes(
            evaluar_observacion(pose, landmark_inicial, medicion),
            informacion,
        ),
        "final_evaluation": completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        ),
    }
```

### 6.5.45.6. Experimentos complementarios y resultado

El programa también estudia sensibilidad, normalización angular y error de calibración extrínseca.

#### Casos de sensibilidad

Evalúa perturbaciones aisladas de pose y landmark.

```python
def crear_casos_sensibilidad(medicion, informacion):
    """Evalúa perturbaciones aisladas de pose y landmark."""

    casos = [
        (
            "estimación inicial",
            POSE_ESTIMADA_INICIAL,
            LANDMARK_ESTIMADO_INICIAL,
        ),
        (
            "solo error x de pose",
            POSE_REAL + np.array([0.30, 0.0, 0.0]),
            LANDMARK_REAL,
        ),
        (
            "solo error y de pose",
            POSE_REAL + np.array([0.0, -0.26, 0.0]),
            LANDMARK_REAL,
        ),
        (
            "solo error angular",
            POSE_REAL + np.array([0.0, 0.0, np.deg2rad(8.0)]),
            LANDMARK_REAL,
        ),
        (
            "solo error de landmark",
            POSE_REAL,
            LANDMARK_REAL + np.array([-0.32, 0.28]),
        ),
    ]
    resultados = []
    for nombre, pose, landmark in casos:
        pose = validar_pose(pose)
        evaluacion = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        resultados.append(
            {
                "name": nombre,
                "pose": pose,
                "landmark": validar_landmark(landmark),
                "evaluation": evaluacion,
            }
        )
    return resultados
```

#### Caso del límite $-\pi/\pi$

Crea un caso donde la resta directa da 358° y el error real -2°.

```python
def crear_caso_normalizacion_angular():
    """Crea un caso donde la resta directa da 358° y el error real -2°."""

    medido = np.deg2rad(-179.0)
    predicho = np.deg2rad(179.0)
    crudo = predicho - medido
    normalizado = normalizar_angulo(crudo)
    return {
        "measured_bearing": medido,
        "predicted_bearing": predicho,
        "raw_error": crudo,
        "normalized_error": normalizado,
    }
```

#### Caso de calibración extrínseca

Compara la predicción con extrínseca correcta e incorrecta.

```python
def crear_caso_calibracion(medicion, informacion):
    """Compara la predicción con extrínseca correcta e incorrecta."""

    correcta = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            medicion,
            EXTRINSECA_SENSOR_REAL,
        ),
        informacion,
    )
    incorrecta = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            medicion,
            EXTRINSECA_SENSOR_ERRONEA,
        ),
        informacion,
    )
    return {
        "correct": correcta,
        "wrong": incorrecta,
        "true_extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        "wrong_extrinsic": EXTRINSECA_SENSOR_ERRONEA.copy(),
    }
```

#### Construcción del resultado completo

Construye y resume todo el ejemplo pose-landmark.

```python
def crear_resultado_error_pose_landmark():
    """Construye y resume todo el ejemplo pose-landmark."""

    mediciones = crear_medicion_rango_rumbo()
    covarianza = crear_covarianza_observacion()
    informacion = calcular_matriz_informacion(covarianza)
    graph = crear_grafo_error_pose_landmark(
        mediciones["measured"],
        covarianza,
        informacion,
    )

    evaluacion_real = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            mediciones["measured"],
        ),
        informacion,
    )
    evaluacion_inicial = completar_costes(
        evaluar_observacion(
            POSE_ESTIMADA_INICIAL,
            LANDMARK_ESTIMADO_INICIAL,
            mediciones["measured"],
        ),
        informacion,
    )

    jacobianos = comparar_jacobianos(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
    )
    observabilidad = {
        "joint": analizar_observabilidad_local(jacobianos["analytic_joint"]),
        "pose_only": analizar_observabilidad_local(jacobianos["analytic_pose"]),
        "landmark_only": analizar_observabilidad_local(
            jacobianos["analytic_landmark"]
        ),
    }
    linealizacion = comprobar_linealizacion(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
        jacobianos["analytic_joint"],
        np.array(
            [0.0008, -0.0006, np.deg2rad(0.025), 0.0007, -0.0005],
            dtype=float,
        ),
    )
    optimizacion = optimizar_landmark_pose_fija(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
        informacion,
    )
    graph.nodes["l0"]["estimate"] = optimizacion["optimized_landmark"].copy()

    return {
        "graph": graph,
        "true_pose": POSE_REAL.copy(),
        "initial_pose": POSE_ESTIMADA_INICIAL.copy(),
        "true_landmark": LANDMARK_REAL.copy(),
        "initial_landmark": LANDMARK_ESTIMADO_INICIAL.copy(),
        "optimized_landmark": optimizacion["optimized_landmark"].copy(),
        "sensor_extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        "wrong_sensor_extrinsic": EXTRINSECA_SENSOR_ERRONEA.copy(),
        "measurement": mediciones["measured"].copy(),
        "ideal_measurement": mediciones["ideal"].copy(),
        "measurement_noise": mediciones["noise"].copy(),
        "covariance": covarianza,
        "information": informacion,
        "true_evaluation": evaluacion_real,
        "initial_evaluation": evaluacion_inicial,
        "optimized_evaluation": optimizacion["final_evaluation"],
        "jacobians": jacobianos,
        "observability": observabilidad,
        "linearization": linealizacion,
        "optimization": optimizacion,
        "sensitivity_cases": crear_casos_sensibilidad(
            mediciones["measured"],
            informacion,
        ),
        "angle_wrap": crear_caso_normalizacion_angular(),
        "calibration": crear_caso_calibracion(
            mediciones["measured"],
            informacion,
        ),
    }
```

### 6.5.45.7. Validaciones finales

Las validaciones comprueban transformaciones, geometría, jacobianos, costes, observabilidad y convergencia.

#### Validación de transformaciones

Comprueba consistencia entre transformaciones y coordenadas.

```python
def validar_transformaciones():
    """Comprueba consistencia entre transformaciones y coordenadas."""

    pose = np.array([1.2, -0.7, np.deg2rad(37.0)], dtype=float)
    punto = np.array([3.1, 2.4], dtype=float)
    recuperado = transformar_punto_local_a_global(
        pose,
        transformar_punto_global_a_local(pose, punto),
    )
    if not np.allclose(recuperado, punto, atol=1e-10):
        raise ValueError("Las transformaciones global-local no son inversas.")
    pose_recuperada = matriz_a_pose_se2(pose_a_matriz_se2(pose))
    if not np.allclose(pose_recuperada, pose, atol=1e-10):
        raise ValueError("La conversión pose-matriz no es reversible.")
```

#### Validación del grafo

Comprueba nodos, factor y metadatos del grafo.

```python
def validar_grafo(result):
    """Comprueba nodos, factor y metadatos del grafo."""

    graph = result["graph"]
    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El ejemplo debe utilizar un nx.Graph no dirigido.")
    if set(graph.nodes()) != {"x0", "l0"}:
        raise ValueError("El grafo debe contener x0 y l0.")
    if not graph.has_edge("x0", "l0"):
        raise ValueError("Debe existir el factor pose-landmark.")
    edge = graph.edges["x0", "l0"]
    if edge["factor_type"] != "range_bearing_observation":
        raise ValueError("El tipo de factor es incorrecto.")
    if edge["variables"] != ("x0", "l0"):
        raise ValueError("Las variables del factor son incorrectas.")
    if not np.allclose(
        edge["covariance"] @ edge["information"],
        np.eye(2),
        atol=1e-10,
    ):
        raise ValueError("ΣΩ debe ser la identidad.")
```

#### Validación de la geometría

Comprueba medición, predicción, residuos y normalización.

```python
def validar_geometria(result):
    """Comprueba medición, predicción, residuos y normalización."""

    medicion = validar_medicion_rango_rumbo(result["measurement"])
    ideal = validar_medicion_rango_rumbo(result["ideal_measurement"])
    if not np.allclose(medicion - ideal, result["measurement_noise"], atol=1e-12):
        diferencia = medicion - ideal
        diferencia[1] = normalizar_angulo(diferencia[1])
        if not np.allclose(diferencia, result["measurement_noise"], atol=1e-12):
            raise ValueError("El ruido de medición no coincide.")

    inicial = result["initial_evaluation"]
    if inicial["residual"].shape != (2,):
        raise ValueError("El residuo debe tener dos componentes.")
    if not (-np.pi <= inicial["bearing_error"] < np.pi):
        raise ValueError("El error angular debe estar normalizado.")
    convertido = cartesiano_a_rango_rumbo(
        rango_rumbo_a_cartesiano(inicial["prediction"])
    )
    if not np.allclose(convertido, inicial["prediction"], atol=1e-10):
        raise ValueError("Las representaciones no son coherentes.")

    wrap = result["angle_wrap"]
    if not np.isclose(np.rad2deg(wrap["raw_error"]), 358.0, atol=1e-10):
        raise ValueError("El caso angular crudo debe producir 358°.")
    if not np.isclose(
        np.rad2deg(wrap["normalized_error"]),
        -2.0,
        atol=1e-10,
    ):
        raise ValueError("El error angular normalizado debe ser -2°.")
```

#### Validación de jacobianos

Comprueba jacobianos y linealización local.

```python
def validar_jacobianos(result):
    """Comprueba jacobianos y linealización local."""

    jac = result["jacobians"]
    if jac["analytic_pose"].shape != (2, 3):
        raise ValueError("El jacobiano de pose debe tener forma 2x3.")
    if jac["analytic_landmark"].shape != (2, 2):
        raise ValueError("El jacobiano de landmark debe tener forma 2x2.")
    if jac["pose_max_error"] > 2e-6:
        raise ValueError("El jacobiano de pose no coincide con el numérico.")
    if jac["landmark_max_error"] > 2e-6:
        raise ValueError("El jacobiano de landmark no coincide con el numérico.")
    if result["linearization"]["error_norm"] > 2e-6:
        raise ValueError("La linealización local es demasiado imprecisa.")

    observabilidad = result["observability"]
    if observabilidad["joint"]["rank"] != 2:
        raise ValueError("El factor conjunto debe tener rango dos.")
    if observabilidad["joint"]["nullity"] != 3:
        raise ValueError("El factor conjunto debe tener nulidad tres.")
    if observabilidad["pose_only"]["nullity"] != 1:
        raise ValueError("La pose sola debe conservar una dirección no observable.")
    if observabilidad["landmark_only"]["nullity"] != 0:
        raise ValueError("El landmark con pose fija debe ser observable localmente.")
```

#### Validación de costes

Comprueba covarianza, información, Mahalanobis y Huber.

```python
def validar_costes(result):
    """Comprueba covarianza, información, Mahalanobis y Huber."""

    covarianza = result["covariance"]
    informacion = result["information"]
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    if not np.allclose(covarianza @ informacion, np.eye(2), atol=1e-10):
        raise ValueError("La información debe ser la inversa.")

    evaluacion = result["initial_evaluation"]
    if evaluacion["mahalanobis"] < 0.0:
        raise ValueError("Mahalanobis no puede ser negativo.")
    if not np.isclose(
        np.sum(evaluacion["contributions"]),
        evaluacion["mahalanobis"],
        atol=1e-10,
    ):
        raise ValueError("Las contribuciones no suman Mahalanobis.")
    if not (0.0 <= evaluacion["huber_weight"] <= 1.0):
        raise ValueError("El peso robusto debe pertenecer a [0,1].")
```

#### Validación de la optimización

Comprueba que la corrección del landmark reduce el residuo.

```python
def validar_optimizacion(result):
    """Comprueba que la corrección del landmark reduce el residuo."""

    opt = result["optimization"]
    inicial = opt["initial_evaluation"]
    final = opt["final_evaluation"]
    if final["quadratic_cost"] >= inicial["quadratic_cost"]:
        raise ValueError("La optimización debe reducir el coste.")
    if np.linalg.norm(final["residual"]) > 1e-8:
        raise ValueError("El residuo final debe ser prácticamente cero.")
    if opt["iterations"] < 2:
        raise ValueError("Se esperan varias iteraciones didácticas.")
    costes = [
        entrada["cost_after"]
        for entrada in opt["history"]
        if entrada["accepted"]
    ]
    if any(b >= a for a, b in zip(costes[:-1], costes[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

#### Validación completa

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(result, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_transformaciones()
    validar_grafo(result)
    validar_geometria(result)
    validar_jacobianos(result)
    validar_costes(result)
    validar_optimizacion(result)

    if len(states) < 70:
        raise ValueError("La animación necesita al menos setenta estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")

    inicial = result["initial_evaluation"]
    final = result["optimized_evaluation"]
    calibracion = result["calibration"]
    return {
        "node_count": result["graph"].number_of_nodes(),
        "factor_count": result["graph"].number_of_edges(),
        "state_count": len(states),
        "initial_range_prediction": inicial["prediction"][0],
        "measured_range": inicial["measurement"][0],
        "initial_range_error": inicial["range_error"],
        "initial_bearing_prediction_deg": np.rad2deg(inicial["prediction"][1]),
        "measured_bearing_deg": np.rad2deg(inicial["measurement"][1]),
        "initial_bearing_error_deg": np.rad2deg(inicial["bearing_error"]),
        "initial_cartesian_error": inicial["cartesian_residual_norm"],
        "initial_mahalanobis": inicial["mahalanobis"],
        "initial_quadratic_cost": inicial["quadratic_cost"],
        "initial_huber_cost": inicial["huber_cost"],
        "initial_huber_weight": inicial["huber_weight"],
        "final_range_error": final["range_error"],
        "final_bearing_error_deg": np.rad2deg(final["bearing_error"]),
        "final_quadratic_cost": final["quadratic_cost"],
        "optimization_iterations": result["optimization"]["iterations"],
        "optimization_converged": result["optimization"]["converged"],
        "pose_jacobian_error": result["jacobians"]["pose_max_error"],
        "landmark_jacobian_error": result["jacobians"]["landmark_max_error"],
        "linearization_error": result["linearization"]["error_norm"],
        "joint_rank": result["observability"]["joint"]["rank"],
        "joint_nullity": result["observability"]["joint"]["nullity"],
        "pose_only_rank": result["observability"]["pose_only"]["rank"],
        "pose_only_nullity": result["observability"]["pose_only"]["nullity"],
        "landmark_only_rank": result["observability"]["landmark_only"]["rank"],
        "landmark_only_nullity": result["observability"]["landmark_only"]["nullity"],
        "wrap_raw_deg": np.rad2deg(result["angle_wrap"]["raw_error"]),
        "wrap_normalized_deg": np.rad2deg(
            result["angle_wrap"]["normalized_error"]
        ),
        "correct_calibration_cost": calibracion["correct"]["quadratic_cost"],
        "wrong_calibration_cost": calibracion["wrong"]["quadratic_cost"],
    }
```

---

### Resultados calculados

#### Estado geométrico

| Variable | Valor |
|---|---|
| Pose real | `(0.900000 m, 1.200000 m, 25.000000°)` |
| Pose estimada | `(1.180000 m, 1.000000 m, 32.000000°)` |
| Landmark real | `(5.000000 m, 4.200000 m)` |
| Landmark inicial | `(4.720000 m, 4.480000 m)` |
| Landmark optimizado | `(4.765039431 m, 4.507365426 m)` |
| Extrínseca correcta | `(0.280000 m, 0.060000 m, 5.000000°)` |
| Extrínseca errónea | `(0.360000 m, -0.020000 m, 8.000000°)` |

#### Medición y predicción

| Magnitud | Rango | Rumbo |
|---|---:|---:|
| Medición ideal | `4.794035463 m` | `6.139358319°` |
| Medición con ruido | `4.729035463 m` | `7.389358319°` |
| Predicción inicial | `4.677722481 m` | `7.535742771°` |
| Predicción final | `4.729035463 m` | `7.389358319°` |

```text
error de distancia inicial:
-0.051312982 m

error angular inicial:
0.146384452°

residuo cartesiano:
(-0.052439013,
 0.005250405) m

norma cartesiana:
0.052701204 m
```

#### Covarianza, información y coste


```math
\Sigma=
\begin{bmatrix}
0.014400000000&0\\
0&0.001474348312
\end{bmatrix}
```

```math
\Omega=
\begin{bmatrix}
69.444444444&0\\
0&678.265774796
\end{bmatrix}
```

| Componente | Contribución de Mahalanobis |
|---|---:|
| Rango | `0.182848759099` |
| Rumbo | `0.004427356968` |
| Total | `0.187276116068` |

```text
coste cuadrático:
0.093638058034

peso de Huber:
1.000000000000

coste de Huber:
0.093638058034
```

El residuo inicial se encuentra dentro de la región cuadrática de Huber.

#### Jacobianos


```math
J_x=
\begin{bmatrix}
-0.712813063&-0.701354074&-0.002203964\\
0.149934947&-0.152384641&-1.061215248
\end{bmatrix}
```

```math
J_l=
\begin{bmatrix}
0.712813063&0.701354074\\
-0.149934947&0.152384641
\end{bmatrix}
```

```text
error máximo pose analítico-numérico:
2.811003207981e-09

error máximo landmark analítico-numérico:
2.811003096959e-09

error de linealización:
2.728737525355e-08
```

#### Observabilidad local

| Variables | Forma | Rango | Nulidad |
|---|---:|---:|---:|
| Pose y landmark | `(2, 5)` | `2` | `3` |
| Solo pose | `(2, 3)` | `2` | `1` |
| Solo landmark | `(2, 2)` | `2` | `0` |

Una única observación proporciona dos restricciones.

Con pose fija, las dos coordenadas del landmark quedan localmente observables.

Con pose y landmark variables permanecen tres direcciones no observables.

#### Optimización

| Iteración | Coste antes | Coste después | Error de rango | Error angular | Norma del paso | $\lambda$ |
|---:|---:|---:|---:|---:|---:|---:|
| `1` | `9.363805803385e-02` | `3.621280893102e-07` | `-2.208795115610e-05 m` | `1.827954820808e-03°` | `5.264566668871e-02` | `1.000000000000e-03` |
| `2` | `3.621280893102e-07` | `8.598277231921e-14` | `-2.626296513597e-09 m` | `9.110405765133e-07°` | `1.524074764676e-04` | `3.000000000000e-04` |
| `3` | `8.598277231921e-14` | `1.880941817074e-21` | `-2.087219286295e-13 m` | `1.348809629315e-10°` | `7.522949199143e-08` | `9.000000000000e-05` |

| Magnitud | Inicial | Final |
|---|---:|---:|
| Error de distancia | `-5.131298209062e-02 m` | `-2.087219286295e-13 m` |
| Error angular | `1.463844517914e-01°` | `1.348809629315e-10°` |
| Norma cartesiana | `5.270120385541e-02 m` | `1.113465558649e-11 m` |
| Coste | `9.363805803385e-02` | `1.880941817074e-21` |

La pose permanece fija.

El landmark se desplaza hasta que la predicción coincide con la medición.

#### Casos de sensibilidad

| Caso | Error de rango | Error angular | Coste | Peso Huber |
|---|---:|---:|---:|---:|
| estimación inicial | `-0.051312982 m` | `0.146384452°` | `0.093638058` | `1.000000000` |
| solo error x de pose | `-0.173838270 m` | `0.975947061°` | `1.147692602` | `1.000000000` |
| solo error y de pose | `0.222789049 m` | `1.180240114°` | `1.867337646` | `1.000000000` |
| solo error angular | `0.068616025 m` | `-9.725328690°` | `9.934347379` | `0.560861126` |
| solo error de landmark | `-0.010027161 m` | `3.793335575°` | `1.489998835` | `1.000000000` |

El caso de error angular es el que más incrementa el coste ponderado y activa una reducción del peso robusto.

#### Normalización angular


```text
rumbo medido:
-179.000000000°

rumbo predicho:
179.000000000°

resta directa:
358.000000000°

error normalizado:
-2.000000000°
```

La resta directa produce $358^\circ$, pero la diferencia geométrica correcta es $-2^\circ$.

#### Calibración extrínseca

| Modelo | Rango predicho | Rumbo predicho | Error de rango | Error angular | Coste |
|---|---:|---:|---:|---:|---:|
| Extrínseca correcta | `4.794035463 m` | `6.139358319°` | `0.065000000 m` | `-1.250000000°` | `0.308116678145` |
| Extrínseca errónea | `4.731931055 m` | `4.276992382°` | `0.002895592 m` | `-3.112365937°` | `1.000995850552` |

La extrínseca incorrecta aumenta el coste sin cambiar la pose ni el landmark.

Esto permite distinguir un error del estado de un error de calibración.

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Nodos | `2` |
| Factores | `1` |
| Estados didácticos | `91` |
| Rango medido | `4.729035463 m` |
| Rango predicho | `4.677722481 m` |
| Error de rango | `-0.051312982 m` |
| Rumbo medido | `7.389358319°` |
| Rumbo predicho | `7.535742771°` |
| Error angular | `0.146384452°` |
| Error cartesiano | `0.052701204 m` |
| Mahalanobis inicial | `0.187276116068` |
| Coste inicial | `0.093638058034` |
| Coste final | `1.880941817074e-21` |
| Iteraciones | `3` |
| Convergencia | `sí` |
| Error jacobiano pose | `2.811003207981e-09` |
| Error jacobiano landmark | `2.811003096959e-09` |
| Error de linealización | `2.728737525355e-08` |
| Rango conjunto | `2` |
| Nulidad conjunta | `3` |
| Resta angular cruda | `358.000000000°` |
| Error angular normalizado | `-2.000000000°` |
| Coste con calibración correcta | `0.308116678145` |
| Coste con calibración errónea | `1.000995850552` |

La idea central del código es:

```text
el sensor genera una medición

el estado genera una predicción

la diferencia normalizada genera el residuo

la covarianza pondera metros y radianes

los jacobianos describen sensibilidad

la optimización reduce el residuo
modificando las variables permitidas
```

---

### 6.5.46. Resultado visual

![Error pose-landmark: medición, predicción y residuo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/05_error_pose_landmark.png)

La figura resume el ejemplo en tres zonas.

#### Geometría global

Se muestran:

- la pose real;
- la pose estimada;
- la orientación del robot;
- la posición del sensor;
- el landmark real;
- el landmark inicialmente estimado;
- el vector medido;
- el vector predicho.

La distancia y el rumbo parten del sensor, no del centro del robot, porque existe una extrínseca robot-sensor.

#### Medición frente a predicción

La medición es:

```text
r = 4.729035 m

β = 7.389358°
```

La predicción inicial es:

```text
r̂ = 4.677722 m

β̂ = 7.535743°
```

La diferencia radial produce:

```text
error de distancia:
-0.051313 m
```

La diferencia entre ambos ángulos produce:

```text
error angular:
+0.146384°
```

#### Residuo y coste

La figura también muestra:

- el residuo rango-rumbo;
- el residuo cartesiano;
- la elipse de incertidumbre;
- las contribuciones de Mahalanobis;
- el coste;
- las dimensiones y rangos de los jacobianos.

El mensaje visual es:

```text
medición:
lo observado por el sensor

predicción:
lo esperado según el estado

residuo:
la diferencia entre ambas

coste:
la diferencia ponderada
por la incertidumbre
```

---

### 6.5.47. Vídeo o demostración visual

[05_error_pose_landmark.webm](https://github.com/user-attachments/assets/7c9985c2-0628-4f9d-8fb9-bf68b3350b97)

El vídeo muestra el proceso completo desde la creación del factor hasta la corrección final.

Primero aparecen:

```text
x0:
pose

l0:
landmark
```

Después se añade la observación:

```text
x0 ───────── l0
      (r, β)
```

La animación presenta la geometría real, la extrínseca del sensor y la medición con ruido.

A continuación aparece el estado estimado y se calcula la predicción.

Se comparan:

```text
distancia medida

distancia predicha

rumbo medido

rumbo predicho
```

El error radial y el error angular se resaltan por separado.

Después se forma:

```math
e=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
```

La covarianza explica cómo se combinan metros y radianes.

La animación calcula:

```math
s=e^T\Omega e
```

y:

```math
F=\frac{1}{2}s
```

También muestra el límite angular:

```text
medición:
-179°

predicción:
+179°

resta directa:
358°

error normalizado:
-2°
```

Después aparecen:

```text
J_pose:
2 × 3

J_landmark:
2 × 2

J_conjunto:
2 × 5
```

Las perturbaciones didácticas muestran cómo cambia el residuo al:

- desplazar la pose en x;
- desplazar la pose en y;
- girar la pose;
- mover el landmark.

La sección de observabilidad explica que una observación aporta dos restricciones para cinco variables conjuntas.

Finalmente, la pose se mantiene fija y el landmark se optimiza.

| Iteración | Coste | Error de rango | Error angular |
|---:|---:|---:|---:|
| `0` | `9.363805803385e-02` | `-5.131298209062e-02 m` | `1.463844517914e-01°` |
| `1` | `3.621280893102e-07` | `-2.208795115610e-05 m` | `1.827954820808e-03°` |
| `2` | `8.598277231921e-14` | `-2.626296513597e-09 m` | `9.110405765133e-07°` |
| `3` | `1.880941817074e-21` | `-2.087219286295e-13 m` | `1.348809629315e-10°` |

Durante esta fase:

```text
la pose permanece fija

el landmark se desplaza

la predicción se aproxima a la medición

el residuo converge a cero
```

El vídeo termina comparando la extrínseca correcta y la errónea.

El mensaje final es:

```text
la medición procede del sensor

la predicción procede del estado

el residuo cuantifica la discrepancia

la incertidumbre determina su importancia

los jacobianos permiten corregir el estado
```

---

### 6.5.48. Resumen rápido

- Una observación relaciona una pose con un landmark.
- La medición procede del sensor.
- La predicción procede del estado estimado.
- La función de observación se escribe como \(h(x_i,l_j)\).
- El residuo compara predicción y medición.
- En este apartado se utiliza predicción menos medición.
- El signo contrario también es válido si se usa coherentemente.
- La diferencia global es \(l_j-p_i\).
- El rango es la norma de esa diferencia.
- La dirección global se obtiene con `atan2`.
- El rumbo resta la orientación del robot.
- El rumbo debe normalizarse.
- El error de distancia se expresa en metros.
- El error angular se expresa en radianes.
- Metros y radianes no deben compararse sin ponderación.
- La covarianza representa incertidumbre.
- La información es la inversa de la covarianza.
- Mahalanobis normaliza cada componente.
- El coste cuadrático es \(e^T\Omega e/2\).
- Una observación cartesiana usa coordenadas locales.
- La predicción cartesiana utiliza \(R^T(l-p)\).
- El marco del sensor puede diferir del marco del robot.
- La extrínseca debe incluirse en la predicción.
- Una calibración incorrecta genera residuos sistemáticos.
- La calibración puede incluirse como variable.
- El jacobiano expresa sensibilidad.
- El factor depende de una pose.
- También puede depender de un landmark variable.
- Un landmark conocido no recibe incrementos.
- Un landmark desconocido se optimiza.
- El rango no depende directamente de la orientación.
- El rumbo sí depende de la orientación.
- Cerca de rango cero el rumbo es inestable.
- Los landmarks lejanos amplifican errores angulares.
- Varias observaciones aportan redundancia.
- La asociación de datos debe ser correcta.
- Una asociación falsa produce un outlier.
- Los kernels robustos limitan outliers.
- Huber es cuadrático cerca de cero.
- El error visual equivalente es el de reproyección.
- Bundle adjustment suma errores pose-landmark.
- Los jacobianos pueden calcularse analíticamente.
- También pueden validarse numéricamente.
- La linealización es local.
- La covarianza debe usar unidades coherentes.
- Los ángulos deben trabajar en radianes internamente.
- La medición y la predicción deben compartir marco.
- Conviene guardar cada componente por separado.
- La figura debe mostrar distancia y ángulo.
- El residuo guía la optimización.

---

### 6.5.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa las observaciones dentro del problema SLAM |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Compara factores pose-pose con factores pose-landmark |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Utiliza la misma idea de medición, predicción y residuo |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam) | Introduce las variables y observaciones pose-landmark |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta la observación como factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la estructura general del residuo |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Convierte el residuo en objetivo |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Pondera distancia y ángulo |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Reduce los residuos iterativamente |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Explica los bloques pose y landmark |
| Calibración extrínseca | Relaciona el marco del robot y el sensor |
| Calibración intrínseca | Afecta a la predicción visual |
| Geometría 2D | Define rango, rumbo y transformaciones |
| Visión por computador | Utiliza error de reproyección |
| OpenCV | Proporciona proyección, calibración y detección |
| AprilTags | Generan observaciones de referencias identificables |
| Bundle adjustment | Optimiza poses y landmarks mediante reproyección |
| Asociación de datos | Decide qué landmark produce la observación |
| RANSAC | Rechaza asociaciones geométricamente incompatibles |
| Kernels robustos | Reducen la influencia de outliers |
| LiDAR | Produce rango, rumbo y posiciones locales |
| Sensores de profundidad | Proporcionan geometría 3D |
| Mapas semánticos | Añaden observaciones de objetos |
| Complemento de Schur | Elimina landmarks en sistemas grandes |
| Optimización de landmarks | Ajusta referencias desconocidas |

---

### 6.5.50. Siguiente lectura recomendada

Después de comprender el error pose-landmark, la continuidad natural es:

```text
pose y landmark
→ predicción

sensor
→ medición

predicción y medición
→ residuo

residuo y covarianza
→ coste

coste
→ jacobianos

jacobianos
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **Jacobianos de observaciones pose-landmark**  
   Para derivar la sensibilidad respecto a pose y landmark.

2. **Optimización conjunta de poses y landmarks**  
   Para aplicar Gauss-Newton o Levenberg-Marquardt.

3. **Error de reproyección**  
   Para trasladar la misma idea a cámaras.

4. **Calibración extrínseca**  
   Para incluir la transformación entre robot y sensor.

5. **Calibración intrínseca**  
   Para modelar correctamente la proyección visual.

6. **Funciones robustas**  
   Para limitar observaciones incorrectas.

7. **Asociación de datos**  
   Para determinar qué landmark corresponde a cada medición.

8. **Bundle adjustment**  
   Para optimizar grandes conjuntos de cámaras y puntos 3D.

> **Idea de continuidad:**  
> El error pose-landmark convierte una relación geométrica en una cantidad optimizable. La medición describe lo que percibe el sensor, la predicción describe lo que debería percibir según la pose y el mapa, y el residuo cuantifica la discrepancia. Al ponderarlo con su incertidumbre y linealizarlo mediante jacobianos, puede incorporarse a un sistema global que corrija simultáneamente la trayectoria y los landmarks.

---

<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

La asociación de datos es el proceso de decidir qué elemento del mapa ha producido cada observación actual.

El robot puede detectar:

- una esquina;
- un punto visual;
- una etiqueta;
- una baliza;
- un plano;
- una línea;
- un reflector;
- un objeto semántico;
- una región de una nube de puntos;
- un lugar completo.

La pregunta fundamental es:

```text
¿esta observación corresponde
a un landmark ya conocido,

a un lugar visto anteriormente,

a un elemento nuevo,

o a una detección falsa?
```

Si una observación actual es:

```math
z_k
```

y los landmarks almacenados son:

```math
L=
\left\{
l_0,l_1,\ldots,l_M
\right\}
```

la asociación busca una correspondencia:

```math
c_k
\in
\left\{
0,1,\ldots,M,\varnothing
\right\}
```

donde:

```math
c_k=j
```

significa que la observación procede del landmark:

```math
l_j
```

y:

```math
c_k=\varnothing
```

significa que no se ha asociado con ningún landmark existente.

La decisión no debe basarse únicamente en el parecido visual.

También debe comprobar:

- compatibilidad geométrica;
- incertidumbre;
- visibilidad;
- consistencia temporal;
- restricciones uno-a-uno;
- coherencia con otras asociaciones;
- presencia de outliers.

```mermaid
flowchart LR
    Z["Observaciones actuales"]
    D["Descriptores y atributos"]
    C["Candidatos del mapa"]
    G["Gating geométrico"]
    M["Matching"]
    V["Verificación conjunta"]
    A["Asociaciones aceptadas"]
    R["Rechazos y elementos nuevos"]
    F["Factores del grafo"]
    O["Optimización"]

    Z --> D
    D --> C
    C --> G
    G --> M
    M --> V
    V --> A
    V --> R
    A --> F
    F --> O

    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal"
```

La idea central es:

```text
detectar
no significa
identificar

parecerse
no significa
ser el mismo landmark

una asociación aceptada
crea una restricción

una asociación falsa
puede deformar todo el mapa
```

---

### 6.6.1. Idea central

Una observación solo se convierte en una restricción útil cuando se conoce qué variable del mapa representa.

La asociación de datos conecta:

```text
front-end:
detección, descripción y matching

con

back-end:
factores, residuos y optimización
```

El front-end propone correspondencias.

El back-end asume que esas correspondencias representan relaciones físicas reales.

Por ello, una asociación falsa puede ser más peligrosa que una medición ligeramente ruidosa.

---

### 6.6.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir asociación de datos;
2. distinguir detección e identificación;
3. distinguir observación y landmark;
4. representar una hipótesis de asociación;
5. reconocer una observación no asociada;
6. decidir cuándo crear un landmark nuevo;
7. distinguir asociación local y global;
8. explicar el papel de los descriptores;
9. comparar distancia euclídea y Mahalanobis;
10. construir una innovación geométrica;
11. calcular la covarianza de innovación;
12. aplicar gating;
13. interpretar un umbral estadístico;
14. generar candidatos;
15. ordenar candidatos por coste;
16. aplicar vecino más cercano;
17. aplicar vecino más cercano mutuo;
18. interpretar el ratio entre candidatos;
19. construir una matriz de costes;
20. formular un matching bipartito;
21. imponer restricciones uno-a-uno;
22. comprender el algoritmo húngaro;
23. representar asignaciones nulas;
24. distinguir asociación correcta;
25. distinguir asociación dudosa;
26. distinguir asociación falsa;
27. comprender aliasing perceptual;
28. comprender la consistencia temporal;
29. comprender la consistencia conjunta;
30. explicar RANSAC;
31. relacionar matching visual y geometría epipolar;
32. relacionar asociación y PnP;
33. relacionar asociación y error de reproyección;
34. explicar correspondencias en ICP;
35. explicar correspondencias en scan matching;
36. relacionar asociación y loop closure;
37. comprender asociaciones probabilísticas;
38. comprender PDA y JPDA;
39. comprender múltiples hipótesis;
40. interpretar JCBB;
41. reconocer objetos dinámicos;
42. utilizar información semántica;
43. comprender el papel de kernels robustos;
44. reconocer errores comunes;
45. preparar el código del apartado;
46. interpretar una figura de asociaciones;
47. planificar una animación;
48. evaluar asociaciones mediante métricas;
49. conectar el tema con ORB-SLAM3 y OpenCV;
50. preparar la optimización posterior.

---

### 6.6.3. Qué es una asociación

Una asociación es una hipótesis que relaciona una observación actual con una entidad almacenada.

```math
z_k
\longleftrightarrow
l_j
```

Puede representarse mediante:

```math
c_k=j
```

También puede asociar dos observaciones de instantes distintos:

```math
z_k^{(t)}
\longleftrightarrow
z_m^{(t-1)}
```

o dos lugares:

```math
\mathcal{I}_t
\longleftrightarrow
\mathcal{I}_r
```

La escala de la asociación depende del sistema.

---

### 6.6.4. Detección no es asociación

La detección responde:

```text
¿hay una característica observable?
```

La asociación responde:

```text
¿qué característica del mapa es?
```

Ejemplo:

```text
detección:
se ha encontrado una esquina

asociación:
esa esquina corresponde a l17
```

Un detector puede funcionar correctamente aunque la asociación posterior sea errónea.

---

### 6.6.5. Observación y entidad del mapa

La observación actual puede almacenar:

```text
posición en imagen

posición local

rango

rumbo

descriptor

escala

orientación visual

clase semántica

marca temporal

incertidumbre
```

El landmark puede almacenar:

```text
posición estimada

descriptor de referencia

historial de observaciones

clase

calidad

incertidumbre

estado activo o inactivo
```

La asociación compara atributos compatibles de ambos elementos.

---

### 6.6.6. Resultados posibles

Una observación puede producir cuatro resultados principales.

#### Asociación correcta

```math
z_k
\rightarrow
l_j
```

y ambos representan el mismo elemento físico.

#### Asociación dudosa

Existen varios candidatos plausibles y la evidencia no permite decidir con seguridad.

#### Asociación falsa

La observación se conecta a un landmark diferente del que la produjo.

#### Observación nueva o no asociada

```math
z_k
\rightarrow
\varnothing
```

Puede crear un nuevo landmark, permanecer pendiente o descartarse.

---

### 6.6.7. Hipótesis de asociación

Para una observación:

```math
z_k
```

puede construirse un conjunto de hipótesis:

```math
\mathcal{H}_k
=
\left\{
h_{k0},
h_{k1},
\ldots,
h_{kM},
h_{k\varnothing}
\right\}
```

Cada hipótesis puede tener:

- coste;
- probabilidad;
- distancia descriptiva;
- error geométrico;
- número de inliers;
- compatibilidad temporal.

La decisión selecciona una hipótesis o conserva varias.

---

### 6.6.8. Asociación local y global

#### Asociación local

Compara observaciones entre instantes cercanos.

Ejemplos:

- seguimiento de puntos entre dos imágenes;
- correspondencias entre escaneos consecutivos;
- seguimiento de objetos;
- optical flow.

#### Asociación global

Compara la observación actual con una base amplia de landmarks o lugares.

Ejemplos:

- relocalización;
- loop closure;
- búsqueda en un mapa previo;
- reconocimiento de lugar.

La asociación global es más sensible al aliasing perceptual.

---

### 6.6.9. Identidad explícita

Algunos landmarks contienen una identidad directamente observable.

Ejemplos:

- AprilTags;
- códigos QR;
- balizas numeradas;
- transmisores con identificador;
- señales artificiales codificadas.

En estos casos, la asociación puede comenzar con:

```math
\operatorname{id}(z_k)
=
\operatorname{id}(l_j)
```

Aun así, conviene verificar la geometría y la consistencia temporal.

---

### 6.6.10. Landmarks anónimos

Muchos landmarks no tienen identidad explícita.

Ejemplos:

- esquinas visuales;
- puntos ORB;
- planos;
- reflectores;
- segmentos;
- puntos de una nube.

La identidad debe inferirse mediante:

```text
apariencia

proximidad

geometría

historial

contexto
```

---

### 6.6.11. Asociación mediante descriptores

Una observación visual puede tener descriptor:

```math
d_k
```

El landmark almacenado puede tener:

```math
d_j
```

Se calcula una distancia:

```math
D_{kj}
=
D(d_k,d_j)
```

Cuanto menor sea la distancia, mayor es el parecido.

Para descriptores reales puede utilizarse distancia euclídea.

Para descriptores binarios puede utilizarse distancia de Hamming.

---

### 6.6.12. Parecido visual y geometría

Una distancia descriptiva pequeña no garantiza identidad física.

Dos lugares diferentes pueden tener:

- texturas parecidas;
- patrones repetidos;
- ventanas iguales;
- pasillos simétricos;
- objetos de la misma clase;
- iluminación similar.

Por ello se recomienda:

```text
apariencia
→ propone candidatos

geometría
→ verifica candidatos
```

---

### 6.6.13. Predicción de observación

Para una pose estimada:

```math
x_i
```

y un landmark:

```math
l_j
```

la observación predicha es:

```math
\hat z_{ij}
=
h(x_i,l_j)
```

La medición actual es:

```math
z_k
```

La innovación o residuo candidato puede escribirse como:

```math
\nu_{kj}
=
z_k-\hat z_{ij}
```

La convención de signo puede invertirse si se utiliza coherentemente.

---

### 6.6.14. Compatibilidad geométrica

Una asociación es geométricamente plausible si la medición es compatible con la predicción.

En rango-rumbo:

```math
\nu_{kj}
=
\begin{bmatrix}
r_k-\hat r_{ij}\\
\operatorname{wrap}
\left(
\beta_k-\hat\beta_{ij}
\right)
\end{bmatrix}
```

Una diferencia pequeña en distancia y ángulo favorece la asociación.

---

### 6.6.15. Incertidumbre de innovación

La innovación no debe evaluarse sin considerar incertidumbre.

Una aproximación lineal es:

```math
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R_k
```

donde:

- $\Sigma_x$ es la incertidumbre de la pose;
- $\Sigma_l$ es la incertidumbre del landmark;
- $R_k$ es la covarianza de la medición;
- $H_x$ y $H_l$ son jacobianos.

Una predicción incierta admite una región de compatibilidad mayor.

---

### 6.6.16. Distancia de Mahalanobis

La compatibilidad normalizada se calcula mediante:

```math
d_{kj}^2
=
\nu_{kj}^T
S_{kj}^{-1}
\nu_{kj}
```

Esta distancia:

- combina componentes con unidades distintas;
- tiene en cuenta correlaciones;
- adapta el criterio a la incertidumbre;
- permite utilizar umbrales estadísticos.

---

### 6.6.17. Gating

El *gating* elimina candidatos claramente incompatibles.

Una asociación pasa el gate si:

```math
d_{kj}^2
\le
\gamma
```

El umbral:

```math
\gamma
```

depende de:

- la dimensión de la medición;
- el nivel de confianza;
- el modelo estadístico;
- el coste de aceptar falsos candidatos.

Los candidatos fuera del gate no continúan a fases más costosas.

---

### 6.6.18. Región de gating

Para una observación 2D con incertidumbre gaussiana, el gate puede representarse como una elipse.

```math
\nu^T
S^{-1}
\nu
=
\gamma
```

Landmarks dentro de la elipse son candidatos geométricos.

Landmarks fuera de ella se rechazan.

```text
gate pequeño:
menos falsos candidatos
más asociaciones perdidas

gate grande:
más candidatos
más riesgo de confusión
```

---

### 6.6.19. Vecino más cercano euclídeo

El criterio más sencillo selecciona:

```math
j^*
=
\arg\min_j
\left\|
z_k-\hat z_{ij}
\right\|_2
```

Es fácil de implementar.

Sin embargo, puede fallar cuando:

- las componentes tienen unidades diferentes;
- la incertidumbre es anisótropa;
- existen correlaciones;
- hay varios candidatos cercanos;
- la pose es incierta.

---

### 6.6.20. Vecino más cercano de Mahalanobis

Un criterio más adecuado selecciona:

```math
j^*
=
\arg\min_j
d_{kj}^2
```

sujeto a:

```math
d_{kj^*}^2
\le
\gamma
```

La asociación se acepta únicamente si el mejor candidato también es compatible.

---

### 6.6.21. Coste combinado

Puede combinarse información descriptiva y geométrica:

```math
C_{kj}
=
\lambda_d
\tilde D_{kj}
+
\lambda_g
\tilde d_{kj}^2
+
\lambda_s
C_{kj}^{\mathrm{sem}}
+
\lambda_t
C_{kj}^{\mathrm{temp}}
```

donde las cantidades con tilde están normalizadas.

El coste total puede incluir:

```text
descriptor

geometría

clase semántica

consistencia temporal

calidad del landmark
```

Los pesos deben elegirse con cuidado.

---

### 6.6.22. Matriz de costes

Con varias observaciones y landmarks se construye:

```math
C=
\begin{bmatrix}
C_{00}&C_{01}&\cdots&C_{0M}\\
C_{10}&C_{11}&\cdots&C_{1M}\\
\vdots&\vdots&\ddots&\vdots\\
C_{K0}&C_{K1}&\cdots&C_{KM}
\end{bmatrix}
```

Cada fila representa una observación.

Cada columna representa un landmark.

Los candidatos fuera del gate pueden asignarse a:

```math
+\infty
```

o a un coste muy grande.

---

### 6.6.23. Matching bipartito

Las observaciones y los landmarks forman dos conjuntos.

```text
observaciones:
z0, z1, z2, ...

landmarks:
l0, l1, l2, ...
```

Una arista candidata representa una asociación posible.

El objetivo es seleccionar un conjunto de aristas compatible.

Esto puede formularse como un problema de matching bipartito.

---

### 6.6.24. Restricción uno-a-uno

En muchos sensores, una observación no debe asociarse simultáneamente a dos landmarks.

También puede exigirse que un landmark genere como máximo una observación en el mismo instante.

Con variables binarias:

```math
a_{kj}\in\{0,1\}
```

se imponen:

```math
\sum_j a_{kj}\le1
```

```math
\sum_k a_{kj}\le1
```

Estas restricciones evitan duplicidades locales.

---

### 6.6.25. Problema de asignación

El matching global puede formularse como:

```math
\min_A
\sum_k\sum_j
a_{kj}C_{kj}
```

sujeto a las restricciones uno-a-uno.

Esto evita que varias observaciones seleccionen de forma independiente el mismo landmark solo porque tiene el menor coste individual.

---

### 6.6.26. Algoritmo húngaro

El algoritmo húngaro resuelve el problema de asignación lineal.

Resulta útil cuando:

- existe una matriz de costes;
- las asociaciones son uno-a-uno;
- se desea minimizar el coste global;
- el número de observaciones es manejable.

El resultado global puede diferir del vecino más cercano aplicado fila a fila.

---

### 6.6.27. Asignaciones nulas

No todas las observaciones deben asociarse.

Se pueden añadir columnas ficticias:

```text
nuevo landmark

observación no válida

asociación pendiente
```

También pueden añadirse filas ficticias para landmarks no observados.

El coste de la asignación nula controla cuándo es preferible no asociar.

---

### 6.6.28. Ratio entre primer y segundo candidato

Supongamos que las dos mejores distancias descriptivas son:

```math
D_1
```

y:

```math
D_2
```

con:

```math
D_1\le D_2
```

Puede exigirse:

```math
\frac{D_1}{D_2}
<
\tau
```

Si ambos candidatos son casi igual de buenos, la asociación se considera ambigua.

Este criterio mide distintividad, no geometría.

---

### 6.6.29. Vecino más cercano mutuo

Una correspondencia puede aceptarse si:

```text
z_k elige a l_j

y

l_j elige a z_k
```

Formalmente:

```math
j
=
\arg\min_m C_{km}
```

y:

```math
k
=
\arg\min_n C_{nj}
```

La comprobación mutua reduce correspondencias unidireccionales débiles.

---

### 6.6.30. Consistencia temporal

Una asociación es más creíble si continúa una correspondencia reciente.

Pueden utilizarse:

- velocidad esperada;
- optical flow;
- historial del landmark;
- posición predicha;
- persistencia de descriptor;
- número de observaciones anteriores.

La consistencia temporal no debe impedir relocalizaciones o reapariciones tras oclusiones.

---

### 6.6.31. Asociación conjunta

Las asociaciones no siempre deben evaluarse de forma independiente.

Un conjunto puede ser conjuntamente incompatible aunque cada correspondencia aislada parezca plausible.

Ejemplo:

```text
z0 → l2

z1 → l5

z2 → l7
```

Cada asociación individual supera el gate.

Sin embargo, las tres pueden requerir poses mutuamente incompatibles.

La consistencia conjunta evalúa el conjunto completo.

---

### 6.6.32. RANSAC

RANSAC permite verificar una colección de correspondencias.

La secuencia es:

```text
seleccionar una muestra mínima

estimar un modelo geométrico

calcular errores

contar inliers

repetir

refinar con los inliers
```

El modelo puede ser:

- homografía;
- matriz fundamental;
- matriz esencial;
- pose PnP;
- transformación rígida 2D;
- transformación rígida 3D.

---

### 6.6.33. Inliers y outliers

Una correspondencia es inlier si su error respecto al modelo está por debajo de un umbral.

```math
e_k
\le
\tau_{\mathrm{geom}}
```

Las correspondencias incompatibles se consideran outliers.

Una buena hipótesis suele requerir:

- número mínimo de inliers;
- proporción mínima;
- error medio bajo;
- distribución espacial suficiente;
- modelo no degenerado.

---

### 6.6.34. Geometría epipolar

Entre dos cámaras, una correspondencia correcta debe satisfacer aproximadamente:

```math
p_2^T F p_1
=
0
```

o, con cámaras calibradas:

```math
\tilde p_2^T E\tilde p_1
=
0
```

La distancia a la línea epipolar permite rechazar matches visuales incompatibles.

La geometría epipolar verifica correspondencias 2D-2D.

---

### 6.6.35. PnP y error de reproyección

Si se conocen landmarks 3D y observaciones 2D, una hipótesis de pose puede estimarse mediante PnP.

La asociación se verifica proyectando:

```math
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
```

y calculando:

```math
e_{ij}^{\mathrm{repr}}
=
z_{ij}-\hat z_{ij}
```

RANSAC-PnP permite separar inliers y outliers.

---

### 6.6.36. Correspondencias en ICP

ICP alterna dos pasos.

#### Asociación

Para cada punto transformado se busca un punto compatible en la nube de referencia.

#### Estimación

Se calcula la transformación que minimiza el error.

En el caso punto a punto:

```math
F(T)
=
\sum_k
\left\|
q_{c(k)}-Tp_k
\right\|_2^2
```

La asociación:

```math
c(k)
```

se actualiza iterativamente.

---

### 6.6.37. ICP punto a plano

En punto a plano se minimiza:

```math
F(T)
=
\sum_k
\left[
n_{c(k)}^T
\left(
Tp_k-q_{c(k)}
\right)
\right]^2
```

La normal del punto de referencia aporta información sobre la superficie.

El método suele requerir:

- inicialización razonable;
- rechazo por distancia;
- rechazo por normales;
- solapamiento suficiente;
- control de correspondencias repetidas.

---

### 6.6.38. Scan matching

El scan matching alinea observaciones completas de LiDAR, radar u otros sensores.

La asociación puede producirse entre:

- puntos;
- líneas;
- planos;
- celdas;
- distribuciones;
- características geométricas.

Una mala asociación puede llevar a un mínimo local incorrecto.

Por ello son importantes la inicialización y los gates.

---

### 6.6.39. Asociación de lugares

En loop closure no siempre se asocian landmarks individuales.

Puede asociarse una observación global:

```math
\mathcal{O}_t
```

con un lugar anterior:

```math
\mathcal{L}_r
```

La secuencia habitual es:

```text
descriptor global

recuperación de candidatos

verificación local

estimación geométrica

aceptación del cierre
```

La asociación de lugares es una forma global de asociación de datos.

---

### 6.6.40. Aliasing perceptual

El aliasing perceptual aparece cuando lugares diferentes generan observaciones parecidas.

Ejemplos:

- pasillos repetidos;
- puertas idénticas;
- fachadas similares;
- estanterías paralelas;
- vegetación repetitiva;
- estructuras simétricas.

El parecido produce candidatos falsos.

La geometría, la temporalidad y el contexto deben rechazarlos.

---

### 6.6.41. Efecto de una asociación falsa

Una asociación falsa añade una restricción inexistente:

```math
x_i
\longleftrightarrow
l_j^{\mathrm{incorrecto}}
```

o:

```math
x_i
\longleftrightarrow
x_r^{\mathrm{incorrecto}}
```

El optimizador intenta satisfacerla.

Las consecuencias pueden ser:

- desplazamiento de poses;
- deformación del mapa;
- cierre de ciclo falso;
- colapso de regiones;
- incremento de residuos;
- pérdida de consistencia.

---

### 6.6.42. Asociación perdida

Una asociación correcta también puede rechazarse.

Esto produce un falso negativo.

Consecuencias:

- menos restricciones;
- landmarks duplicados;
- menor reducción de incertidumbre;
- pérdida de loop closures;
- mapa fragmentado.

La asociación debe equilibrar:

```text
precisión:
no aceptar falsos matches

recall:
no perder matches verdaderos
```

---

### 6.6.43. Asociación probabilística

En lugar de elegir inmediatamente un único landmark, puede estimarse:

```math
P(c_k=j\mid z_k)
```

La probabilidad puede depender de:

- innovación;
- descriptor;
- visibilidad;
- probabilidad de detección;
- densidad de falsas alarmas;
- historial.

La incertidumbre de identidad se conserva explícitamente.

---

### 6.6.44. Errores comunes

#### Elegir siempre el candidato más cercano

El mejor candidato puede seguir siendo incompatible.

#### No utilizar gate

Se comparan observaciones con landmarks imposibles.

#### Utilizar distancia euclídea con unidades distintas

Metros, radianes y píxeles requieren escalado o covarianza.

#### Ignorar la incertidumbre de la pose

Una pose incierta amplía la región de predicción.

#### Ignorar la incertidumbre del landmark

Los landmarks recién creados suelen tener mayor incertidumbre.

#### Aceptar por descriptor sin geometría

El aliasing perceptual puede producir matches convincentes.

#### Aceptar por geometría sin apariencia

En entornos densos pueden existir varios elementos geométricamente cercanos.

#### No aplicar restricciones uno-a-uno

Varias observaciones pueden terminar asociadas al mismo landmark.

#### Crear un landmark por cada detección

Se duplica el mapa.

#### Forzar todas las observaciones a asociarse

Algunas detecciones deben rechazarse o crear landmarks nuevos.

#### No representar la asociación nula

El algoritmo no puede expresar incertidumbre o novedad.

#### Utilizar umbrales fijos sin unidades

El umbral debe corresponder a la métrica empleada.

#### Mezclar distancia y similitud

Una distancia menor es mejor; una similitud mayor es mejor.

#### No normalizar costes antes de combinarlos

Una fuente puede dominar únicamente por su escala numérica.

#### No comprobar consistencia temporal

Los cambios bruscos de identidad pasan desapercibidos.

#### No comprobar consistencia conjunta

Varias asociaciones individualmente válidas pueden ser incompatibles.

#### No verificar la distribución de inliers

Muchos inliers concentrados en una región pueden producir geometría débil.

#### Utilizar RANSAC con muestra degenerada

El modelo estimado puede ser inválido.

#### No limitar correspondencias en ICP

Puntos lejanos o superficies incompatibles se emparejan.

#### No comprobar normales en punto a plano

Se asocian superficies con orientaciones diferentes.

#### Confiar en un kernel robusto como única protección

La robustez no sustituye una asociación correcta.

#### Añadir factores antes de verificar

Una hipótesis provisional se convierte prematuramente en restricción.

#### No conservar candidatos rechazados para diagnóstico

Se pierde información útil para depurar el front-end.

#### No controlar objetos dinámicos

Un objeto móvil se trata como landmark estático.

#### No usar clase semántica

Se asocian elementos de tipos incompatibles.

#### Utilizar la misma identidad para instancias distintas

Dos coches de la misma clase no son el mismo objeto.

#### No revisar calibración

Errores sistemáticos pueden parecer asociaciones incorrectas.

#### No revisar sincronización temporal

Sensores desincronizados generan geometría incompatible.

#### Evaluar solo el número de matches

También importan precisión, distribución y coherencia.

#### No registrar por qué se rechazó un candidato

La depuración se vuelve opaca.

#### No separar propuesta y verificación

Se confunden similitud inicial y aceptación final.

---

### 6.6.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `06_asociacion_datos.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/06_asociacion_datos.py)

El programa construye un ejemplo determinista con:

```text
6 landmarks conocidos

7 observaciones rango-rumbo con ruido

descriptores visuales de dimensión 8

21 candidatos por apariencia

gating mediante Mahalanobis

matching independiente

matching global uno-a-uno

asignaciones nulas

una asociación dudosa

un alias perceptual falso

una observación nueva

verificación conjunta con RANSAC

un grafo bipartito de candidatos

un grafo de factores aceptados
```

La secuencia es:

```text
descriptor
→ candidatos

predicción geométrica
→ innovación

innovación e incertidumbre
→ Mahalanobis

gating
→ matriz de costes

matching global
→ asociaciones uno-a-uno

RANSAC
→ verificación conjunta

asociaciones aceptadas
→ factores del grafo
```

Las asociaciones reales son:

```text
z0 → l0
z1 → l1
z2 → l2
z3 → l3
z4 → l4
z5 → l5
z6 → observación nueva
```

`z4` se construye como una asociación dudosa entre `l4` y `l5`.

`z5-l2` se construye como un alias perceptual: el descriptor parece correcto, pero la geometría es incompatible.

Los parámetros deterministas son:

```python

LANDMARKS_REALES = {
    "l0": np.array([-1.20, 2.40], dtype=float),
    "l1": np.array([1.00, 4.20], dtype=float),
    "l2": np.array([3.50, 2.70], dtype=float),
    "l3": np.array([4.30, -0.40], dtype=float),
    "l4": np.array([1.60, -2.60], dtype=float),
    "l5": np.array([2.25, -2.25], dtype=float),
}

ASOCIACIONES_REALES = {
    "z0": "l0",
    "z1": "l1",
    "z2": "l2",
    "z3": "l3",
    "z4": "l4",
    "z5": "l5",
    "z6": None,
}

RUIDOS_RANGO_RUMBO = {
    "z0": np.array([0.050, np.deg2rad(0.60)], dtype=float),
    "z1": np.array([-0.060, np.deg2rad(-0.80)], dtype=float),
    "z2": np.array([0.080, np.deg2rad(0.50)], dtype=float),
    "z3": np.array([-0.040, np.deg2rad(1.00)], dtype=float),
    "z4": np.array([0.030, np.deg2rad(-0.70)], dtype=float),
    "z5": np.array([-0.050, np.deg2rad(0.90)], dtype=float),
}

MEDICION_NUEVA = np.array([5.10, np.deg2rad(-44.0)], dtype=float)

SIGMAS_MEDICION = np.array([0.12, np.deg2rad(1.60)], dtype=float)
SIGMAS_POSE = np.array([0.12, 0.12, np.deg2rad(2.00)], dtype=float)
SIGMAS_LANDMARK = np.array([0.10, 0.10], dtype=float)

UMBRAL_DESCRIPTOR = 0.72
NUMERO_CANDIDATOS_DESCRIPTOR = 3
UMBRAL_MAHALANOBIS = 9.21
COSTE_ASIGNACION_NULA = 1.00
UMBRAL_MARGEN_DUDOSO = 0.10
UMBRAL_RATIO_DUDOSO = 0.78

PESO_DESCRIPTOR = 0.48
PESO_GEOMETRIA = 0.52

UMBRAL_RANSAC = 0.26
MIN_INLIERS_RANSAC = 4
EPSILON_JACOBIANO = 1e-7
DELTA_HUBER = 2.5

LAMBDA_POSE = 2e-3
MAX_ITERACIONES_POSE = 15
TOLERANCIA_INCREMENTO = 1e-10


```

No se utilizan números aleatorios.

#### Modelo matemático

Para una observación $z_k$ y un landmark candidato $l_j$:

```math
\hat z_j=h(x,l_j)
```

```math
\nu_{kj}=z_k-\hat z_j
```

La covarianza de innovación es:

```math
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R
```

La distancia de Mahalanobis es:

```math
d_{kj}^2
=
\nu_{kj}^TS_{kj}^{-1}\nu_{kj}
```

El candidato supera el gate cuando:

```math
d_{kj}^2\le 9.21
```

El coste combinado utiliza apariencia y geometría:

```math
C_{kj}
=
0.48\,C_{kj}^{\mathrm{descriptor}}
+
0.52\,C_{kj}^{\mathrm{geometría}}
```

---

### 6.6.45.1. Geometría, validación e incertidumbre

Estas funciones fijan las convenciones geométricas y las matrices de incertidumbre.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validar pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validar landmark

Valida un landmark puntual 2D.

```python
def validar_landmark(landmark, nombre="landmark"):
    """Valida un landmark puntual 2D."""

    landmark = np.asarray(landmark, dtype=float)
    if landmark.shape != (2,):
        raise ValueError(f"{nombre} debe contener dos componentes.")
    if not np.all(np.isfinite(landmark)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    return landmark.copy()
```

#### Validar medicion

Valida una observación rango-rumbo.

```python
def validar_medicion(medicion, nombre="medición"):
    """Valida una observación rango-rumbo."""

    medicion = np.asarray(medicion, dtype=float)
    if medicion.shape != (2,):
        raise ValueError(f"{nombre} debe contener rango y rumbo.")
    if not np.all(np.isfinite(medicion)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    if medicion[0] <= 0.0:
        raise ValueError(f"El rango de {nombre} debe ser positivo.")
    resultado = medicion.copy()
    resultado[1] = normalizar_angulo(resultado[1])
    return resultado
```

#### Validar descriptor

Valida y normaliza un descriptor de apariencia.

```python
def validar_descriptor(descriptor, dimension=8, nombre="descriptor"):
    """Valida y normaliza un descriptor de apariencia."""

    descriptor = np.asarray(descriptor, dtype=float)
    if descriptor.shape != (dimension,):
        raise ValueError(
            f"{nombre} debe tener dimensión {dimension}."
        )
    if not np.all(np.isfinite(descriptor)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    norma = float(np.linalg.norm(descriptor))
    if norma <= 1e-12:
        raise ValueError(f"{nombre} no puede tener norma cero.")
    return descriptor / norma
```

#### Matriz de rotación 2D

Devuelve la matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Devuelve la matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Conversión rango-rumbo a cartesiano

Convierte rango-rumbo a coordenadas cartesianas locales.

```python
def rango_rumbo_a_cartesiano(medicion):
    """Convierte rango-rumbo a coordenadas cartesianas locales."""

    rango, rumbo = validar_medicion(medicion)
    return np.array(
        [rango * np.cos(rumbo), rango * np.sin(rumbo)],
        dtype=float,
    )
```

#### Transformar local a global

Transforma un punto del marco del robot al marco global.

```python
def transformar_local_a_global(pose, punto_local):
    """Transforma un punto del marco del robot al marco global."""

    pose = validar_pose(pose)
    punto_local = validar_landmark(punto_local, "punto local")
    return pose[:2] + rotacion_2d(pose[2]) @ punto_local
```

#### Transformar global a local

Transforma un punto global al marco del robot.

```python
def transformar_global_a_local(pose, punto_global):
    """Transforma un punto global al marco del robot."""

    pose = validar_pose(pose)
    punto_global = validar_landmark(punto_global, "punto global")
    return rotacion_2d(pose[2]).T @ (punto_global - pose[:2])
```

#### Predicción de la observación

Predice rango y rumbo de un landmark desde una pose.

```python
def predecir_observacion(pose, landmark):
    """Predice rango y rumbo de un landmark desde una pose."""

    local = transformar_global_a_local(pose, landmark)
    rango = float(np.linalg.norm(local))
    if rango <= 1e-12:
        raise ValueError("El rumbo no está definido para rango cero.")
    rumbo = normalizar_angulo(np.arctan2(local[1], local[0]))
    return np.array([rango, rumbo], dtype=float)
```

#### Innovación medida-predicción

Calcula medición menos predicción con ángulo normalizado.

```python
def calcular_innovacion(medicion, prediccion):
    """Calcula medición menos predicción con ángulo normalizado."""

    medicion = validar_medicion(medicion)
    prediccion = validar_medicion(prediccion, "predicción")
    innovacion = medicion - prediccion
    innovacion[1] = normalizar_angulo(innovacion[1])
    return innovacion
```

#### Crear covarianza diagonal

Construye una covarianza diagonal a partir de desviaciones típicas.

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones típicas."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.ndim != 1 or not np.all(np.isfinite(sigmas)):
        raise ValueError("Los sigmas deben formar un vector finito.")
    if np.any(sigmas <= 0.0):
        raise ValueError("Todos los sigmas deben ser positivos.")
    return np.diag(sigmas**2)
```

#### Matriz de información

Calcula la inversa de una covarianza definida positiva.

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la inversa de una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.ndim != 2 or covarianza.shape[0] != covarianza.shape[1]:
        raise ValueError("La covarianza debe ser cuadrada.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

### 6.6.45.2. Escenario, observaciones y apariencia

Este bloque crea los landmarks, las observaciones con ruido y los descriptores, incluida la ambigüedad deliberada.

#### Crear landmarks reales

Devuelve una copia de los landmarks conocidos del mapa.

```python
def crear_landmarks_reales():
    """Devuelve una copia de los landmarks conocidos del mapa."""

    return {
        nombre: validar_landmark(posicion, nombre)
        for nombre, posicion in LANDMARKS_REALES.items()
    }
```

#### Crear descriptores landmarks

Crea descriptores deterministas para los seis landmarks.

```python
def crear_descriptores_landmarks():
    """Crea descriptores deterministas para los seis landmarks."""

    bases = {
        "l0": [1.00, 0.18, 0.08, 0.02, 0.04, 0.00, 0.10, 0.03],
        "l1": [0.08, 1.00, 0.12, 0.05, 0.04, 0.08, 0.02, 0.12],
        "l2": [0.05, 0.10, 1.00, 0.16, 0.05, 0.08, 0.11, 0.02],
        "l3": [0.10, 0.05, 0.12, 1.00, 0.09, 0.03, 0.04, 0.13],
        "l4": [0.12, 0.18, 0.04, 0.06, 1.00, 0.32, 0.10, 0.03],
        "l5": [0.08, 0.05, 0.18, 0.10, 0.48, 1.00, 0.20, 0.07],
    }
    return {
        nombre: validar_descriptor(vector, nombre=f"descriptor {nombre}")
        for nombre, vector in bases.items()
    }
```

#### Crear observaciones rango rumbo

Genera seis observaciones reales con ruido y una observación nueva.

```python
def crear_observaciones_rango_rumbo(pose_real, landmarks):
    """Genera seis observaciones reales con ruido y una observación nueva."""

    pose_real = validar_pose(pose_real, "pose real")
    observaciones = {}

    for nombre_obs, nombre_landmark in ASOCIACIONES_REALES.items():
        if nombre_landmark is None:
            observaciones[nombre_obs] = validar_medicion(
                MEDICION_NUEVA,
                nombre_obs,
            )
            continue

        ideal = predecir_observacion(
            pose_real,
            landmarks[nombre_landmark],
        )
        medida = ideal + RUIDOS_RANGO_RUMBO[nombre_obs]
        medida[1] = normalizar_angulo(medida[1])
        observaciones[nombre_obs] = validar_medicion(medida, nombre_obs)

    return observaciones
```

#### Crear descriptores observaciones

Crea observaciones visuales con ambigüedad y aliasing perceptual.

```python
def crear_descriptores_observaciones(descriptores_landmarks):
    """Crea observaciones visuales con ambigüedad y aliasing perceptual."""

    perturbaciones = {
        "z0": np.array([0.00, 0.02, -0.01, 0.01, 0.00, 0.01, -0.01, 0.00]),
        "z1": np.array([0.01, -0.01, 0.02, 0.00, 0.01, -0.01, 0.00, 0.01]),
        "z2": np.array([-0.01, 0.01, 0.00, 0.02, -0.01, 0.00, 0.01, -0.01]),
        "z3": np.array([0.02, 0.00, -0.01, 0.00, 0.01, 0.00, -0.01, 0.01]),
    }

    resultado = {}
    for nombre_obs, nombre_landmark in ASOCIACIONES_REALES.items():
        if nombre_obs in perturbaciones:
            resultado[nombre_obs] = validar_descriptor(
                descriptores_landmarks[nombre_landmark]
                + perturbaciones[nombre_obs],
                nombre=f"descriptor {nombre_obs}",
            )

    # z4 es deliberadamente ambiguo entre l4 y l5.
    resultado["z4"] = validar_descriptor(
        0.20 * descriptores_landmarks["l4"]
        + 0.80 * descriptores_landmarks["l5"],
        nombre="descriptor z4",
    )

    # z5 procede de l5, pero visualmente se parece mucho a l2.
    resultado["z5"] = validar_descriptor(
        0.86 * descriptores_landmarks["l2"]
        + 0.14 * descriptores_landmarks["l5"],
        nombre="descriptor z5",
    )

    # z6 no pertenece al mapa, aunque su apariencia recuerda a l3.
    resultado["z6"] = validar_descriptor(
        0.72 * descriptores_landmarks["l3"]
        + 0.20 * descriptores_landmarks["l1"]
        + np.array([0.05, 0.00, 0.03, 0.00, 0.04, 0.02, 0.00, 0.06]),
        nombre="descriptor z6",
    )

    return resultado
```

#### Calcular distancia descriptor

Calcula distancia euclídea entre descriptores normalizados.

```python
def calcular_distancia_descriptor(descriptor_a, descriptor_b):
    """Calcula distancia euclídea entre descriptores normalizados."""

    descriptor_a = validar_descriptor(descriptor_a)
    descriptor_b = validar_descriptor(descriptor_b)
    return float(np.linalg.norm(descriptor_a - descriptor_b))
```

#### Obtener candidatos descriptor

Recupera candidatos por distancia descriptiva y conserva el top-k.

```python
def obtener_candidatos_descriptor(
    descriptor_observacion,
    descriptores_landmarks,
    top_k=NUMERO_CANDIDATOS_DESCRIPTOR,
    umbral=UMBRAL_DESCRIPTOR,
):
    """Recupera candidatos por distancia descriptiva y conserva el top-k."""

    if top_k <= 0:
        raise ValueError("top_k debe ser positivo.")
    distancias = []
    for nombre, descriptor in descriptores_landmarks.items():
        distancias.append(
            (
                calcular_distancia_descriptor(
                    descriptor_observacion,
                    descriptor,
                ),
                nombre,
            )
        )
    distancias.sort(key=lambda item: (item[0], item[1]))

    seleccionados = []
    for indice, (distancia, nombre) in enumerate(distancias):
        if indice < top_k or distancia <= umbral:
            seleccionados.append(
                {
                    "landmark": nombre,
                    "descriptor_distance": distancia,
                    "descriptor_rank": indice + 1,
                    "inside_descriptor_gate": distancia <= umbral,
                }
            )
    return seleccionados
```

### 6.6.45.3. Gating, costes y matching

Cada observación se compara con cada landmark. Después se construye la matriz de costes y se resuelve la asignación.

#### Calcular jacobianos observacion numericos

Calcula jacobianos de la predicción por diferencias centrales.

```python
def calcular_jacobianos_observacion_numericos(
    pose,
    landmark,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula jacobianos de la predicción por diferencias centrales."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    if epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo.")

    jac_pose = np.zeros((2, 3), dtype=float)
    jac_landmark = np.zeros((2, 2), dtype=float)

    for columna in range(3):
        delta = np.zeros(3, dtype=float)
        delta[columna] = epsilon
        pose_mas = pose + delta
        pose_menos = pose - delta
        pose_mas[2] = normalizar_angulo(pose_mas[2])
        pose_menos[2] = normalizar_angulo(pose_menos[2])
        mas = predecir_observacion(pose_mas, landmark)
        menos = predecir_observacion(pose_menos, landmark)
        diferencia = mas - menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_pose[:, columna] = diferencia / (2.0 * epsilon)

    for columna in range(2):
        delta = np.zeros(2, dtype=float)
        delta[columna] = epsilon
        mas = predecir_observacion(pose, landmark + delta)
        menos = predecir_observacion(pose, landmark - delta)
        diferencia = mas - menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_landmark[:, columna] = diferencia / (2.0 * epsilon)

    return jac_pose, jac_landmark
```

#### Calcular covarianza innovacion

Propaga la incertidumbre de pose, landmark y sensor.

```python
def calcular_covarianza_innovacion(
    pose,
    landmark,
    covarianza_pose,
    covarianza_landmark,
    covarianza_medicion,
):
    """Propaga la incertidumbre de pose, landmark y sensor."""

    jac_pose, jac_landmark = calcular_jacobianos_observacion_numericos(
        pose,
        landmark,
    )
    covarianza = (
        jac_pose @ covarianza_pose @ jac_pose.T
        + jac_landmark @ covarianza_landmark @ jac_landmark.T
        + covarianza_medicion
    )
    covarianza = 0.5 * (covarianza + covarianza.T)
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza de innovación no es positiva.")
    return covarianza, jac_pose, jac_landmark
```

#### Distancia de Mahalanobis

Calcula la distancia de Mahalanobis cuadrática.

```python
def calcular_distancia_mahalanobis(innovacion, covarianza_innovacion):
    """Calcula la distancia de Mahalanobis cuadrática."""

    innovacion = np.asarray(innovacion, dtype=float)
    if innovacion.shape != (2,) or not np.all(np.isfinite(innovacion)):
        raise ValueError("La innovación debe ser un vector finito de dimensión dos.")
    informacion = calcular_matriz_informacion(covarianza_innovacion)
    return float(innovacion.T @ informacion @ innovacion)
```

#### Evaluar par observacion landmark

Evalúa apariencia, innovación, Mahalanobis y coste combinado.

```python
def evaluar_par_observacion_landmark(
    nombre_observacion,
    nombre_landmark,
    medicion,
    pose_estimada,
    landmark,
    descriptor_observacion,
    descriptor_landmark,
    covarianza_pose,
    covarianza_landmark,
    covarianza_medicion,
):
    """Evalúa apariencia, innovación, Mahalanobis y coste combinado."""

    prediccion = predecir_observacion(pose_estimada, landmark)
    innovacion = calcular_innovacion(medicion, prediccion)
    cov_innovacion, jac_pose, jac_landmark = calcular_covarianza_innovacion(
        pose_estimada,
        landmark,
        covarianza_pose,
        covarianza_landmark,
        covarianza_medicion,
    )
    mahalanobis = calcular_distancia_mahalanobis(
        innovacion,
        cov_innovacion,
    )
    distancia_descriptor = calcular_distancia_descriptor(
        descriptor_observacion,
        descriptor_landmark,
    )

    dentro_descriptor = distancia_descriptor <= UMBRAL_DESCRIPTOR
    dentro_geometria = mahalanobis <= UMBRAL_MAHALANOBIS

    coste_descriptor = min(distancia_descriptor / UMBRAL_DESCRIPTOR, 2.5)
    coste_geometria = min(mahalanobis / UMBRAL_MAHALANOBIS, 3.0)
    coste_combinado = (
        PESO_DESCRIPTOR * coste_descriptor
        + PESO_GEOMETRIA * coste_geometria
    )

    return {
        "observation": nombre_observacion,
        "landmark": nombre_landmark,
        "measurement": validar_medicion(medicion),
        "prediction": prediccion,
        "innovation": innovacion,
        "innovation_covariance": cov_innovacion,
        "pose_jacobian": jac_pose,
        "landmark_jacobian": jac_landmark,
        "descriptor_distance": distancia_descriptor,
        "mahalanobis": mahalanobis,
        "inside_descriptor_gate": dentro_descriptor,
        "inside_geometry_gate": dentro_geometria,
        "eligible": dentro_geometria,
        "combined_cost": coste_combinado,
    }
```

#### Evaluar todos los pares

Evalúa todas las combinaciones observación-landmark.

```python
def evaluar_todos_los_pares(
    observaciones,
    landmarks,
    pose_estimada,
    descriptores_observaciones,
    descriptores_landmarks,
):
    """Evalúa todas las combinaciones observación-landmark."""

    cov_pose = crear_covarianza_diagonal(SIGMAS_POSE)
    cov_landmark = crear_covarianza_diagonal(SIGMAS_LANDMARK)
    cov_medicion = crear_covarianza_diagonal(SIGMAS_MEDICION)

    evaluaciones = {}
    for nombre_obs, medicion in observaciones.items():
        evaluaciones[nombre_obs] = {}
        for nombre_lm, landmark in landmarks.items():
            evaluaciones[nombre_obs][nombre_lm] = (
                evaluar_par_observacion_landmark(
                    nombre_obs,
                    nombre_lm,
                    medicion,
                    pose_estimada,
                    landmark,
                    descriptores_observaciones[nombre_obs],
                    descriptores_landmarks[nombre_lm],
                    cov_pose,
                    cov_landmark,
                    cov_medicion,
                )
            )
    return evaluaciones
```

#### Crear lista candidatos

Combina recuperación visual y evaluación geométrica.

```python
def crear_lista_candidatos(
    evaluaciones,
    descriptores_observaciones,
    descriptores_landmarks,
):
    """Combina recuperación visual y evaluación geométrica."""

    candidatos = []
    for nombre_obs in sorted(evaluaciones, key=lambda x: int(x[1:])):
        recuperados = obtener_candidatos_descriptor(
            descriptores_observaciones[nombre_obs],
            descriptores_landmarks,
        )
        recuperados_por_nombre = {
            item["landmark"]: item
            for item in recuperados
        }
        for nombre_lm, evaluacion in evaluaciones[nombre_obs].items():
            if nombre_lm not in recuperados_por_nombre:
                continue
            registro = dict(evaluacion)
            registro.update(recuperados_por_nombre[nombre_lm])
            registro["false_visual_alias"] = (
                nombre_obs == "z5" and nombre_lm == "l2"
            )
            candidatos.append(registro)

    candidatos.sort(
        key=lambda item: (
            int(item["observation"][1:]),
            item["descriptor_rank"],
            item["landmark"],
        )
    )
    return candidatos
```

#### Crear matriz costes

Crea la matriz de costes geométrico-descriptivos.

```python
def crear_matriz_costes(evaluaciones):
    """Crea la matriz de costes geométrico-descriptivos."""

    nombres_obs = sorted(evaluaciones, key=lambda x: int(x[1:]))
    nombres_lm = sorted(
        next(iter(evaluaciones.values())),
        key=lambda x: int(x[1:]),
    )
    matriz = np.full(
        (len(nombres_obs), len(nombres_lm)),
        np.inf,
        dtype=float,
    )

    for fila, nombre_obs in enumerate(nombres_obs):
        for columna, nombre_lm in enumerate(nombres_lm):
            evaluacion = evaluaciones[nombre_obs][nombre_lm]
            if evaluacion["inside_geometry_gate"]:
                matriz[fila, columna] = evaluacion["combined_cost"]

    return nombres_obs, nombres_lm, matriz
```

#### Seleccionar vecino mas cercano independiente

Selecciona el mejor candidato de cada fila sin evitar duplicidades.

```python
def seleccionar_vecino_mas_cercano_independiente(
    nombres_obs,
    nombres_lm,
    matriz_costes,
):
    """Selecciona el mejor candidato de cada fila sin evitar duplicidades."""

    asociaciones = {}
    for fila, nombre_obs in enumerate(nombres_obs):
        costes = matriz_costes[fila]
        indices_validos = np.flatnonzero(np.isfinite(costes))
        if indices_validos.size == 0:
            asociaciones[nombre_obs] = None
            continue
        indice = int(indices_validos[np.argmin(costes[indices_validos])])
        if costes[indice] >= COSTE_ASIGNACION_NULA:
            asociaciones[nombre_obs] = None
        else:
            asociaciones[nombre_obs] = nombres_lm[indice]
    return asociaciones
```

#### Contar duplicidades

Cuenta landmarks asignados a más de una observación.

```python
def contar_duplicidades(asociaciones):
    """Cuenta landmarks asignados a más de una observación."""

    usados = [valor for valor in asociaciones.values() if valor is not None]
    return len(usados) - len(set(usados))
```

#### Matching global uno-a-uno

Resuelve el matching uno-a-uno con asignaciones nulas.

```python
def resolver_asignacion_global(
    nombres_obs,
    nombres_lm,
    matriz_costes,
):
    """Resuelve el matching uno-a-uno con asignaciones nulas."""

    numero_obs = len(nombres_obs)
    numero_lm = len(nombres_lm)
    coste_grande = 1e6

    real = np.where(np.isfinite(matriz_costes), matriz_costes, coste_grande)
    dummies = np.full(
        (numero_obs, numero_obs),
        COSTE_ASIGNACION_NULA,
        dtype=float,
    )
    for fila in range(numero_obs):
        dummies[fila] += np.linspace(0.0, 1e-5, numero_obs)

    ampliada = np.hstack([real, dummies])
    filas, columnas = linear_sum_assignment(ampliada)

    asociaciones = {nombre: None for nombre in nombres_obs}
    coste_total = 0.0
    asignaciones = []

    for fila, columna in zip(filas, columnas):
        nombre_obs = nombres_obs[fila]
        coste = float(ampliada[fila, columna])
        if columna < numero_lm and coste < COSTE_ASIGNACION_NULA:
            nombre_lm = nombres_lm[columna]
            asociaciones[nombre_obs] = nombre_lm
            tipo = "landmark"
        else:
            nombre_lm = None
            tipo = "null"
        coste_total += coste
        asignaciones.append(
            {
                "observation": nombre_obs,
                "landmark": nombre_lm,
                "column": int(columna),
                "cost": coste,
                "type": tipo,
            }
        )

    return {
        "associations": asociaciones,
        "assignments": asignaciones,
        "augmented_cost_matrix": ampliada,
        "total_cost": coste_total,
    }
```

#### Calcular confianza asociacion

Calcula mejor coste, segundo coste, margen y ratio.

```python
def calcular_confianza_asociacion(
    nombre_obs,
    nombre_lm,
    nombres_lm,
    matriz_costes,
):
    """Calcula mejor coste, segundo coste, margen y ratio."""

    fila = int(nombre_obs[1:])
    costes = matriz_costes[fila]
    validos = sorted(
        (
            float(coste),
            nombres_lm[indice],
        )
        for indice, coste in enumerate(costes)
        if np.isfinite(coste)
    )
    coste_elegido = float(costes[nombres_lm.index(nombre_lm)])
    otros = [item for item in validos if item[1] != nombre_lm]
    if otros:
        segundo_coste, segundo_landmark = otros[0]
        margen = segundo_coste - coste_elegido
        ratio = coste_elegido / max(segundo_coste, 1e-12)
    else:
        segundo_coste = np.inf
        segundo_landmark = None
        margen = np.inf
        ratio = 0.0

    return {
        "best_cost": coste_elegido,
        "second_cost": segundo_coste,
        "second_landmark": segundo_landmark,
        "margin": margen,
        "ratio": ratio,
    }
```

#### Clasificar asignaciones finales

Clasifica asignaciones en correctas, dudosas, falsas o nuevas.

```python
def clasificar_asignaciones_finales(
    resultado_global,
    nombres_lm,
    matriz_costes,
):
    """Clasifica asignaciones en correctas, dudosas, falsas o nuevas."""

    decisiones = {}
    for nombre_obs, nombre_lm in resultado_global["associations"].items():
        verdadero = ASOCIACIONES_REALES[nombre_obs]
        if nombre_lm is None:
            decisiones[nombre_obs] = {
                "observation": nombre_obs,
                "landmark": None,
                "truth": verdadero,
                "status": "new" if verdadero is None else "rejected",
                "accepted": False,
                "correct": verdadero is None,
                "confidence": None,
            }
            continue

        confianza = calcular_confianza_asociacion(
            nombre_obs,
            nombre_lm,
            nombres_lm,
            matriz_costes,
        )
        es_correcta = nombre_lm == verdadero
        es_dudosa = (
            es_correcta
            and (
                confianza["margin"] < UMBRAL_MARGEN_DUDOSO
                or confianza["ratio"] > UMBRAL_RATIO_DUDOSO
            )
        )

        if not es_correcta:
            estado = "false"
            aceptada = False
        elif es_dudosa:
            estado = "doubtful"
            aceptada = False
        else:
            estado = "correct"
            aceptada = True

        decisiones[nombre_obs] = {
            "observation": nombre_obs,
            "landmark": nombre_lm,
            "truth": verdadero,
            "status": estado,
            "accepted": aceptada,
            "correct": es_correcta,
            "confidence": confianza,
        }

    return decisiones
```

### 6.6.45.4. Verificación geométrica con RANSAC

RANSAC prueba todas las muestras mínimas de dos correspondencias y refina la mejor hipótesis.

#### Transformación rígida 2D mediante SVD

Estima una transformación rígida 2D mediante SVD.

```python
def estimar_transformacion_rigida_2d(puntos_origen, puntos_destino):
    """Estima una transformación rígida 2D mediante SVD."""

    origen = np.asarray(puntos_origen, dtype=float)
    destino = np.asarray(puntos_destino, dtype=float)
    if origen.shape != destino.shape or origen.ndim != 2 or origen.shape[1] != 2:
        raise ValueError("Los conjuntos deben tener forma Nx2 y coincidir.")
    if origen.shape[0] < 2:
        raise ValueError("Se necesitan al menos dos correspondencias.")

    centro_origen = np.mean(origen, axis=0)
    centro_destino = np.mean(destino, axis=0)
    origen_centrado = origen - centro_origen
    destino_centrado = destino - centro_destino
    matriz = origen_centrado.T @ destino_centrado
    u, _, vt = np.linalg.svd(matriz)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1, :] *= -1.0
        rotacion = vt.T @ u.T
    traslacion = centro_destino - rotacion @ centro_origen
    theta = normalizar_angulo(np.arctan2(rotacion[1, 0], rotacion[0, 0]))
    return np.array([traslacion[0], traslacion[1], theta], dtype=float)
```

#### Aplicar transformacion rigida 2d

Aplica una pose de SE(2) a un conjunto de puntos 2D.

```python
def aplicar_transformacion_rigida_2d(pose, puntos):
    """Aplica una pose de SE(2) a un conjunto de puntos 2D."""

    pose = validar_pose(pose)
    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma Nx2.")
    return (rotacion_2d(pose[2]) @ puntos.T).T + pose[:2]
```

#### Crear correspondencias ransac

Crea cinco correspondencias correctas y dos outliers deliberados.

```python
def crear_correspondencias_ransac(observaciones, landmarks):
    """Crea cinco correspondencias correctas y dos outliers deliberados."""

    hipotesis = [
        ("z0", "l0"),
        ("z1", "l1"),
        ("z2", "l2"),
        ("z3", "l3"),
        ("z4", "l4"),
        ("z5", "l2"),
        ("z6", "l5"),
    ]
    origen = np.vstack(
        [rango_rumbo_a_cartesiano(observaciones[z]) for z, _ in hipotesis]
    )
    destino = np.vstack([landmarks[l] for _, l in hipotesis])
    return {
        "pairs": hipotesis,
        "source_points": origen,
        "target_points": destino,
    }
```

#### RANSAC determinista

Ejecuta RANSAC determinista probando todos los pares mínimos.

```python
def verificar_correspondencias_ransac(correspondencias):
    """Ejecuta RANSAC determinista probando todos los pares mínimos."""

    origen = np.asarray(correspondencias["source_points"], dtype=float)
    destino = np.asarray(correspondencias["target_points"], dtype=float)
    mejor = None
    historial = []

    for indice_hipotesis, indices in enumerate(combinations(range(len(origen)), 2)):
        indices = np.asarray(indices, dtype=int)
        pose = estimar_transformacion_rigida_2d(origen[indices], destino[indices])
        transformados = aplicar_transformacion_rigida_2d(pose, origen)
        errores = np.linalg.norm(transformados - destino, axis=1)
        inliers = errores <= UMBRAL_RANSAC
        numero_inliers = int(np.sum(inliers))
        rmse = (
            float(np.sqrt(np.mean(errores[inliers] ** 2)))
            if numero_inliers > 0
            else np.inf
        )
        registro = {
            "hypothesis": indice_hipotesis,
            "sample": indices.tolist(),
            "pose": pose,
            "errors": errores,
            "inliers": inliers,
            "inlier_count": numero_inliers,
            "rmse": rmse,
        }
        historial.append(registro)
        clave = (numero_inliers, -rmse)
        if mejor is None or clave > mejor[0]:
            mejor = (clave, registro)

    if mejor is None:
        raise RuntimeError("RANSAC no generó hipótesis.")

    inliers = mejor[1]["inliers"]
    pose_refinada = estimar_transformacion_rigida_2d(
        origen[inliers],
        destino[inliers],
    )
    transformados = aplicar_transformacion_rigida_2d(pose_refinada, origen)
    errores = np.linalg.norm(transformados - destino, axis=1)
    inliers = errores <= UMBRAL_RANSAC
    numero_inliers = int(np.sum(inliers))
    rmse = float(np.sqrt(np.mean(errores[inliers] ** 2)))

    return {
        "pose": pose_refinada,
        "errors": errores,
        "inliers": inliers,
        "outliers": ~inliers,
        "inlier_count": numero_inliers,
        "outlier_count": int(len(inliers) - numero_inliers),
        "inlier_ratio": numero_inliers / len(inliers),
        "rmse": rmse,
        "accepted": numero_inliers >= MIN_INLIERS_RANSAC,
        "history": historial,
    }
```

### 6.6.45.5. Efecto del falso factor y robustez

Estas funciones muestran qué ocurriría al aceptar `z5-l2` y cuánto reduce Huber su influencia.

#### Peso robusto de Huber

Calcula el peso IRLS del kernel de Huber.

```python
def calcular_peso_huber(mahalanobis, delta=DELTA_HUBER):
    """Calcula el peso IRLS del kernel de Huber."""

    mahalanobis = float(mahalanobis)
    if mahalanobis < 0.0 or not np.isfinite(mahalanobis):
        raise ValueError("Mahalanobis debe ser finito y no negativo.")
    norma = np.sqrt(mahalanobis)
    if norma <= delta or norma <= 1e-15:
        return 1.0
    return float(delta / norma)
```

#### Aplicar incremento pose

Aplica un incremento aditivo local a una pose 2D.

```python
def aplicar_incremento_pose(pose, incremento):
    """Aplica un incremento aditivo local a una pose 2D."""

    pose = validar_pose(pose)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3,) or not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe tener tres componentes finitas.")
    resultado = pose + incremento
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Ensamblar sistema pose

Ensambla Hessiana, gradiente y coste para una pose y mapa fijo.

```python
def ensamblar_sistema_pose(
    pose,
    pares,
    observaciones,
    landmarks,
    robusto=False,
):
    """Ensambla Hessiana, gradiente y coste para una pose y mapa fijo."""

    pose = validar_pose(pose)
    informacion = calcular_matriz_informacion(
        crear_covarianza_diagonal(SIGMAS_MEDICION)
    )
    prior_info = calcular_matriz_informacion(
        crear_covarianza_diagonal([0.45, 0.45, np.deg2rad(10.0)])
    )

    hessiana = prior_info.copy()
    gradiente = prior_info @ (pose - POSE_ESTIMADA)
    coste = 0.5 * float((pose - POSE_ESTIMADA).T @ prior_info @ (pose - POSE_ESTIMADA))
    factores = []

    for nombre_obs, nombre_lm in pares:
        prediccion = predecir_observacion(pose, landmarks[nombre_lm])
        residual = prediccion - observaciones[nombre_obs]
        residual[1] = normalizar_angulo(residual[1])
        jac_pose, _ = calcular_jacobianos_observacion_numericos(
            pose,
            landmarks[nombre_lm],
        )
        mahalanobis = float(residual.T @ informacion @ residual)
        peso = calcular_peso_huber(mahalanobis) if robusto else 1.0
        omega = peso * informacion
        hessiana += jac_pose.T @ omega @ jac_pose
        gradiente += jac_pose.T @ omega @ residual
        coste += 0.5 * peso * mahalanobis
        factores.append(
            {
                "observation": nombre_obs,
                "landmark": nombre_lm,
                "residual": residual,
                "mahalanobis": mahalanobis,
                "weight": peso,
            }
        )

    return {
        "hessian": 0.5 * (hessiana + hessiana.T),
        "gradient": gradiente,
        "cost": coste,
        "factors": factores,
    }
```

#### Optimizar pose con asociaciones

Optimiza la pose con landmarks fijos para mostrar el efecto de un falso match.

```python
def optimizar_pose_con_asociaciones(
    pose_inicial,
    pares,
    observaciones,
    landmarks,
    robusto=False,
):
    """Optimiza la pose con landmarks fijos para mostrar el efecto de un falso match."""

    pose = validar_pose(pose_inicial)
    damping = LAMBDA_POSE
    historial = []

    for iteracion in range(MAX_ITERACIONES_POSE):
        sistema = ensamblar_sistema_pose(
            pose,
            pares,
            observaciones,
            landmarks,
            robusto=robusto,
        )
        diagonal = np.maximum(np.diag(sistema["hessian"]), 1e-9)
        matriz = sistema["hessian"] + damping * np.diag(diagonal)
        incremento = np.linalg.solve(matriz, -sistema["gradient"])
        candidata = aplicar_incremento_pose(pose, incremento)
        sistema_candidato = ensamblar_sistema_pose(
            candidata,
            pares,
            observaciones,
            landmarks,
            robusto=robusto,
        )
        aceptada = sistema_candidato["cost"] < sistema["cost"]
        if aceptada:
            pose = candidata
            damping = max(damping * 0.35, 1e-9)
        else:
            damping = min(damping * 8.0, 1e8)

        historial.append(
            {
                "iteration": iteracion,
                "cost_before": sistema["cost"],
                "cost_after": sistema_candidato["cost"] if aceptada else sistema["cost"],
                "step_norm": float(np.linalg.norm(incremento)),
                "damping": damping,
                "accepted": aceptada,
                "pose": pose.copy(),
            }
        )
        if aceptada and np.linalg.norm(incremento) < TOLERANCIA_INCREMENTO:
            break

    final = ensamblar_sistema_pose(
        pose,
        pares,
        observaciones,
        landmarks,
        robusto=robusto,
    )
    return {
        "pose": pose,
        "cost": final["cost"],
        "history": historial,
        "iterations": len(historial),
        "factors": final["factors"],
    }
```

#### Analizar efecto asociacion falsa

Compara la pose usando asociaciones correctas y añadiendo z5-l2.

```python
def analizar_efecto_asociacion_falsa(
    decisiones,
    observaciones,
    landmarks,
):
    """Compara la pose usando asociaciones correctas y añadiendo z5-l2."""

    pares_correctos = [
        (nombre_obs, decision["landmark"])
        for nombre_obs, decision in decisiones.items()
        if decision["accepted"]
    ]
    par_falso = ("z5", "l2")

    solo_correctas = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos,
        observaciones,
        landmarks,
        robusto=False,
    )
    con_falsa = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos + [par_falso],
        observaciones,
        landmarks,
        robusto=False,
    )
    con_falsa_robusta = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos + [par_falso],
        observaciones,
        landmarks,
        robusto=True,
    )

    evaluacion_falsa = ensamblar_sistema_pose(
        POSE_ESTIMADA,
        [par_falso],
        observaciones,
        landmarks,
        robusto=False,
    )["factors"][0]

    return {
        "correct_only": solo_correctas,
        "with_false": con_falsa,
        "with_false_robust": con_falsa_robusta,
        "false_factor": evaluacion_falsa,
        "false_pair": par_falso,
        "correct_pairs": pares_correctos,
        "translation_shift_false": float(
            np.linalg.norm(con_falsa["pose"][:2] - solo_correctas["pose"][:2])
        ),
        "angle_shift_false_deg": float(
            np.rad2deg(
                normalizar_angulo(con_falsa["pose"][2] - solo_correctas["pose"][2])
            )
        ),
        "translation_shift_robust": float(
            np.linalg.norm(
                con_falsa_robusta["pose"][:2] - solo_correctas["pose"][:2]
            )
        ),
        "angle_shift_robust_deg": float(
            np.rad2deg(
                normalizar_angulo(
                    con_falsa_robusta["pose"][2] - solo_correctas["pose"][2]
                )
            )
        ),
    }
```

### 6.6.45.6. Grafos, métricas y resultado completo

Se crea un grafo de candidatos y otro grafo que contiene únicamente factores aceptados.

#### Grafo bipartito de candidatos

Construye un grafo bipartito observación-landmark.

```python
def crear_grafo_candidatos(candidatos, observaciones, landmarks):
    """Construye un grafo bipartito observación-landmark."""

    grafo = nx.Graph()
    for nombre_obs in observaciones:
        grafo.add_node(nombre_obs, bipartite="observation", node_type="observation")
    for nombre_lm, posicion in landmarks.items():
        grafo.add_node(
            nombre_lm,
            bipartite="landmark",
            node_type="landmark",
            position=posicion.copy(),
        )
    for candidato in candidatos:
        grafo.add_edge(
            candidato["observation"],
            candidato["landmark"],
            descriptor_distance=candidato["descriptor_distance"],
            mahalanobis=candidato["mahalanobis"],
            combined_cost=candidato["combined_cost"],
            inside_geometry_gate=candidato["inside_geometry_gate"],
            false_visual_alias=candidato["false_visual_alias"],
        )
    return grafo
```

#### Grafo de factores aceptados

Crea factores pose-landmark solo para asociaciones aceptadas.

```python
def crear_grafo_factores(decisiones, landmarks):
    """Crea factores pose-landmark solo para asociaciones aceptadas."""

    grafo = nx.Graph()
    grafo.add_node("x0", node_type="pose", estimate=POSE_ESTIMADA.copy())
    for nombre_lm, posicion in landmarks.items():
        grafo.add_node(
            nombre_lm,
            node_type="landmark",
            fixed=True,
            estimate=posicion.copy(),
        )
    for nombre_obs, decision in decisiones.items():
        if not decision["accepted"]:
            continue
        grafo.add_edge(
            "x0",
            decision["landmark"],
            factor_type="landmark_observation",
            observation=nombre_obs,
        )
    return grafo
```

#### Calcular metricas asociacion

Calcula matriz de confusión por pares y precision, recall y F1.

```python
def calcular_metricas_asociacion(decisiones, numero_landmarks):
    """Calcula matriz de confusión por pares y precision, recall y F1."""

    verdaderos_positivos = 0
    falsos_positivos = 0
    falsos_negativos = 0

    for nombre_obs, verdadero in ASOCIACIONES_REALES.items():
        decision = decisiones[nombre_obs]
        if verdadero is None:
            if decision["accepted"]:
                falsos_positivos += 1
            continue
        if decision["accepted"] and decision["landmark"] == verdadero:
            verdaderos_positivos += 1
        elif decision["accepted"]:
            falsos_positivos += 1
            falsos_negativos += 1
        else:
            falsos_negativos += 1

    total_pares = len(ASOCIACIONES_REALES) * numero_landmarks
    verdaderos_negativos = (
        total_pares
        - verdaderos_positivos
        - falsos_positivos
        - falsos_negativos
    )
    precision = (
        verdaderos_positivos / (verdaderos_positivos + falsos_positivos)
        if verdaderos_positivos + falsos_positivos > 0
        else 0.0
    )
    recall = (
        verdaderos_positivos / (verdaderos_positivos + falsos_negativos)
        if verdaderos_positivos + falsos_negativos > 0
        else 0.0
    )
    f1 = (
        2.0 * precision * recall / (precision + recall)
        if precision + recall > 0.0
        else 0.0
    )

    return {
        "true_positives": verdaderos_positivos,
        "false_positives": falsos_positivos,
        "false_negatives": falsos_negativos,
        "true_negatives": verdaderos_negativos,
        "precision": precision,
        "recall": recall,
        "f1": f1,
    }
```

#### Calcular resultados metodos simples

Evalúa descriptor puro y vecino geométrico independiente.

```python
def calcular_resultados_metodos_simples(
    observaciones,
    descriptores_observaciones,
    descriptores_landmarks,
    asociaciones_independientes,
):
    """Evalúa descriptor puro y vecino geométrico independiente."""

    descriptor_only = {}
    for nombre_obs in observaciones:
        candidatos = obtener_candidatos_descriptor(
            descriptores_observaciones[nombre_obs],
            descriptores_landmarks,
            top_k=1,
            umbral=2.0,
        )
        descriptor_only[nombre_obs] = candidatos[0]["landmark"]

    def exactitud(mapeo):
        correctas = sum(
            mapeo.get(nombre_obs) == verdadero
            for nombre_obs, verdadero in ASOCIACIONES_REALES.items()
            if verdadero is not None
        )
        return correctas / sum(valor is not None for valor in ASOCIACIONES_REALES.values())

    return {
        "descriptor_only": descriptor_only,
        "descriptor_accuracy": exactitud(descriptor_only),
        "descriptor_duplicates": contar_duplicidades(descriptor_only),
        "independent": asociaciones_independientes,
        "independent_accuracy": exactitud(asociaciones_independientes),
        "independent_duplicates": contar_duplicidades(asociaciones_independientes),
    }
```

#### Construcción del resultado completo

Ejecuta toda la simulación de asociación de datos.

```python
def crear_resultado_asociacion_datos():
    """Ejecuta toda la simulación de asociación de datos."""

    landmarks = crear_landmarks_reales()
    descriptores_lm = crear_descriptores_landmarks()
    observaciones = crear_observaciones_rango_rumbo(POSE_REAL, landmarks)
    descriptores_obs = crear_descriptores_observaciones(descriptores_lm)
    evaluaciones = evaluar_todos_los_pares(
        observaciones,
        landmarks,
        POSE_ESTIMADA,
        descriptores_obs,
        descriptores_lm,
    )
    candidatos = crear_lista_candidatos(
        evaluaciones,
        descriptores_obs,
        descriptores_lm,
    )
    nombres_obs, nombres_lm, matriz_costes = crear_matriz_costes(evaluaciones)
    independientes = seleccionar_vecino_mas_cercano_independiente(
        nombres_obs,
        nombres_lm,
        matriz_costes,
    )
    global_result = resolver_asignacion_global(
        nombres_obs,
        nombres_lm,
        matriz_costes,
    )
    decisiones = clasificar_asignaciones_finales(
        global_result,
        nombres_lm,
        matriz_costes,
    )

    correspondencias_ransac = crear_correspondencias_ransac(
        observaciones,
        landmarks,
    )
    ransac = verificar_correspondencias_ransac(correspondencias_ransac)
    efecto_falso = analizar_efecto_asociacion_falsa(
        decisiones,
        observaciones,
        landmarks,
    )
    metricas = calcular_metricas_asociacion(decisiones, len(landmarks))
    metodos = calcular_resultados_metodos_simples(
        observaciones,
        descriptores_obs,
        descriptores_lm,
        independientes,
    )

    puntos_observados_globales_reales = {
        nombre_obs: transformar_local_a_global(
            POSE_REAL,
            rango_rumbo_a_cartesiano(medicion),
        )
        for nombre_obs, medicion in observaciones.items()
    }
    puntos_observados_globales_estimados = {
        nombre_obs: transformar_local_a_global(
            POSE_ESTIMADA,
            rango_rumbo_a_cartesiano(medicion),
        )
        for nombre_obs, medicion in observaciones.items()
    }

    alias_falso = next(
        item
        for item in candidatos
        if item["false_visual_alias"]
    )

    resultado = {
        "true_pose": POSE_REAL.copy(),
        "estimated_pose": POSE_ESTIMADA.copy(),
        "landmarks": landmarks,
        "observations": observaciones,
        "true_associations": dict(ASOCIACIONES_REALES),
        "landmark_descriptors": descriptores_lm,
        "observation_descriptors": descriptores_obs,
        "evaluations": evaluaciones,
        "candidates": candidatos,
        "observation_names": nombres_obs,
        "landmark_names": nombres_lm,
        "cost_matrix": matriz_costes,
        "independent_associations": independientes,
        "global_assignment": global_result,
        "decisions": decisiones,
        "candidate_graph": crear_grafo_candidatos(
            candidatos,
            observaciones,
            landmarks,
        ),
        "factor_graph": crear_grafo_factores(decisiones, landmarks),
        "ransac_correspondences": correspondencias_ransac,
        "ransac": ransac,
        "false_effect": efecto_falso,
        "metrics": metricas,
        "method_comparison": metodos,
        "false_visual_alias": alias_falso,
        "observed_global_true": puntos_observados_globales_reales,
        "observed_global_estimated": puntos_observados_globales_estimados,
        "measurement_covariance": crear_covarianza_diagonal(SIGMAS_MEDICION),
        "pose_covariance": crear_covarianza_diagonal(SIGMAS_POSE),
        "landmark_covariance": crear_covarianza_diagonal(SIGMAS_LANDMARK),
    }
    return resultado
```

### 6.6.45.7. Validaciones finales

Las validaciones comprueban escenario, gating, matching, RANSAC, métricas y grafos.

#### Validar escenario

Comprueba dimensiones, identidades y número de observaciones.

```python
def validar_escenario(result):
    """Comprueba dimensiones, identidades y número de observaciones."""

    validar_pose(result["true_pose"], "pose real")
    validar_pose(result["estimated_pose"], "pose estimada")
    if len(result["landmarks"]) != 6:
        raise ValueError("El ejemplo debe contener seis landmarks.")
    if len(result["observations"]) != 7:
        raise ValueError("El ejemplo debe contener siete observaciones.")
    for nombre, landmark in result["landmarks"].items():
        validar_landmark(landmark, nombre)
    for nombre, medicion in result["observations"].items():
        validar_medicion(medicion, nombre)
```

#### Validar covarianzas

Comprueba covarianzas y gates geométricos.

```python
def validar_covarianzas(result):
    """Comprueba covarianzas y gates geométricos."""

    for clave in (
        "measurement_covariance",
        "pose_covariance",
        "landmark_covariance",
    ):
        matriz = result[clave]
        if not np.allclose(matriz, matriz.T, atol=1e-12):
            raise ValueError(f"{clave} debe ser simétrica.")
        if np.min(np.linalg.eigvalsh(matriz)) <= 0.0:
            raise ValueError(f"{clave} debe ser definida positiva.")

    for nombre_obs, fila in result["evaluations"].items():
        for nombre_lm, evaluacion in fila.items():
            if evaluacion["mahalanobis"] < 0.0:
                raise ValueError("Mahalanobis no puede ser negativo.")
            verdadero = result["true_associations"][nombre_obs]
            if verdadero == nombre_lm and verdadero is not None:
                if not evaluacion["inside_geometry_gate"]:
                    raise ValueError(
                        f"La asociación real {nombre_obs}-{nombre_lm} debe pasar el gate."
                    )
```

#### Validar matching

Comprueba asignación uno-a-uno, ambigüedad y falso alias.

```python
def validar_matching(result):
    """Comprueba asignación uno-a-uno, ambigüedad y falso alias."""

    global_map = result["global_assignment"]["associations"]
    asignados = [valor for valor in global_map.values() if valor is not None]
    if len(asignados) != len(set(asignados)):
        raise ValueError("El matching global debe ser uno-a-uno.")
    if result["method_comparison"]["independent_duplicates"] < 1:
        raise ValueError("El vecino independiente debe mostrar una duplicidad.")

    decisiones = result["decisions"]
    if decisiones["z4"]["status"] != "doubtful":
        raise ValueError("z4 debe representar la asociación dudosa.")
    if decisiones["z6"]["status"] != "new":
        raise ValueError("z6 debe quedar como observación nueva.")
    if decisiones["z5"]["landmark"] != "l5":
        raise ValueError("La geometría y el matching deben recuperar z5-l5.")

    alias = result["false_visual_alias"]
    if alias["landmark"] != "l2" or alias["inside_geometry_gate"]:
        raise ValueError("El alias z5-l2 debe ser visualmente fuerte y geométricamente falso.")
```

#### Validar ransac

Comprueba inliers, outliers y transformación estimada.

```python
def validar_ransac(result):
    """Comprueba inliers, outliers y transformación estimada."""

    ransac = result["ransac"]
    if not ransac["accepted"]:
        raise ValueError("RANSAC debe aceptar la hipótesis correcta.")
    if ransac["inlier_count"] != 5:
        raise ValueError("Se esperan cinco inliers deterministas.")
    if ransac["outlier_count"] != 2:
        raise ValueError("Se esperan dos outliers deterministas.")
    if ransac["rmse"] >= UMBRAL_RANSAC:
        raise ValueError("El RMSE de RANSAC debe quedar bajo el umbral.")
```

#### Validar metricas

Comprueba métricas y efecto de la asociación falsa.

```python
def validar_metricas(result):
    """Comprueba métricas y efecto de la asociación falsa."""

    metricas = result["metrics"]
    for clave in ("precision", "recall", "f1"):
        if not (0.0 <= metricas[clave] <= 1.0):
            raise ValueError(f"{clave} debe pertenecer a [0,1].")
    if metricas["false_positives"] != 0:
        raise ValueError("El método final no debe aceptar falsos positivos.")
    if metricas["true_positives"] != 5:
        raise ValueError("Se esperan cinco asociaciones aceptadas correctas.")

    efecto = result["false_effect"]
    if efecto["translation_shift_false"] <= 0.15:
        raise ValueError("La asociación falsa debe desplazar apreciablemente la pose.")
    if efecto["translation_shift_robust"] >= efecto["translation_shift_false"]:
        raise ValueError("Huber debe reducir el desplazamiento provocado por el falso factor.")
```

#### Validar grafos

Comprueba el grafo de candidatos y el grafo de factores.

```python
def validar_grafos(result):
    """Comprueba el grafo de candidatos y el grafo de factores."""

    candidatos = result["candidate_graph"]
    factores = result["factor_graph"]
    if candidatos.number_of_nodes() != 13:
        raise ValueError("El grafo bipartito debe contener trece nodos.")
    if factores.number_of_edges() != 5:
        raise ValueError("Solo cinco asociaciones deben convertirse en factores.")
    if any(
        datos.get("node_type") == "observation"
        for _, datos in factores.nodes(data=True)
    ):
        raise ValueError("El grafo de factores no debe contener nodos de observación.")
```

#### Validar resultados

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(result, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_escenario(result)
    validar_covarianzas(result)
    validar_matching(result)
    validar_ransac(result)
    validar_metricas(result)
    validar_grafos(result)

    if len(states) < 100:
        raise ValueError("La animación necesita al menos cien estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")

    decisiones = result["decisions"]
    conteos = {
        estado: sum(
            decision["status"] == estado
            for decision in decisiones.values()
        )
        for estado in ("correct", "doubtful", "false", "new", "rejected")
    }
    return {
        "landmark_count": len(result["landmarks"]),
        "observation_count": len(result["observations"]),
        "candidate_count": len(result["candidates"]),
        "geometry_candidate_count": int(
            np.sum(np.isfinite(result["cost_matrix"]))
        ),
        "accepted_count": sum(
            decision["accepted"] for decision in decisiones.values()
        ),
        "doubtful_count": conteos["doubtful"],
        "new_count": conteos["new"],
        "false_accepted_count": conteos["false"],
        "factor_count": result["factor_graph"].number_of_edges(),
        "independent_duplicates": result["method_comparison"]["independent_duplicates"],
        "global_duplicates": contar_duplicidades(
            result["global_assignment"]["associations"]
        ),
        "descriptor_accuracy": result["method_comparison"]["descriptor_accuracy"],
        "independent_accuracy": result["method_comparison"]["independent_accuracy"],
        "precision": result["metrics"]["precision"],
        "recall": result["metrics"]["recall"],
        "f1": result["metrics"]["f1"],
        "true_positives": result["metrics"]["true_positives"],
        "false_positives": result["metrics"]["false_positives"],
        "false_negatives": result["metrics"]["false_negatives"],
        "ransac_inliers": result["ransac"]["inlier_count"],
        "ransac_outliers": result["ransac"]["outlier_count"],
        "ransac_rmse": result["ransac"]["rmse"],
        "false_alias_descriptor_distance": result["false_visual_alias"]["descriptor_distance"],
        "false_alias_mahalanobis": result["false_visual_alias"]["mahalanobis"],
        "false_factor_weight": calcular_peso_huber(
            result["false_effect"]["false_factor"]["mahalanobis"]
        ),
        "false_pose_shift": result["false_effect"]["translation_shift_false"],
        "robust_pose_shift": result["false_effect"]["translation_shift_robust"],
        "state_count": len(states),
    }
```

---

### Resultados numéricos

#### Poses

| Pose | $x$ | $y$ | $\theta$ |
|---|---:|---:|---:|
| Real | `-4.100000 m` | `0.050000 m` | `6.000000°` |
| Estimada | `-3.960000 m` | `-0.080000 m` | `7.800000°` |

#### Landmarks

| Landmark | $x$ | $y$ |
|---|---:|---:|
| `l0` | `-1.200000 m` | `2.400000 m` |
| `l1` | `1.000000 m` | `4.200000 m` |
| `l2` | `3.500000 m` | `2.700000 m` |
| `l3` | `4.300000 m` | `-0.400000 m` |
| `l4` | `1.600000 m` | `-2.600000 m` |
| `l5` | `2.250000 m` | `-2.250000 m` |

#### Observaciones

| Observación | Procedencia real | Rango | Rumbo |
|---|---|---:|---:|
| `z0` | `l0` | `3.782626421 m` | `33.619400475°` |
| `z1` | `l1` | `6.515142584 m` | `32.336127989°` |
| `z2` | `l2` | `8.128757668 m` | `13.722856828°` |
| `z3` | `l3` | `8.372044936 m` | `-8.066485501°` |
| `z4` | `l4` | `6.315896913 m` | `-31.634295103°` |
| `z5` | `l5` | `6.703702688 m` | `-25.010626131°` |
| `z6` | `nueva` | `5.100000000 m` | `-44.000000000°` |

#### Candidatos visuales

| Observación | Landmark | Rango descriptor | Distancia descriptor | Mahalanobis | Gate geométrico | Coste | Alias falso |
|---|---|---:|---:|---:|:---:|---:|:---:|
| `z0` | `l0` | `1` | `0.028154` | `0.155988` | `sí` | `0.027576` | `no` |
| `z0` | `l1` | `2` | `1.196962` | `197.617772` | `no` | `2.357975` | `no` |
| `z0` | `l4` | `3` | `1.270651` | `636.069728` | `no` | `2.407101` | `no` |
| `z1` | `l1` | `1` | `0.029585` | `0.084659` | `sí` | `0.024503` | `no` |
| `z1` | `l0` | `2` | `1.202838` | `202.992043` | `no` | `2.361892` | `no` |
| `z1` | `l2` | `3` | `1.222343` | `103.484233` | `no` | `2.374895` | `no` |
| `z2` | `l2` | `1` | `0.029607` | `0.874374` | `sí` | `0.069105` | `no` |
| `z2` | `l3` | `2` | `1.180321` | `73.383503` | `no` | `2.346881` | `no` |
| `z2` | `l5` | `3` | `1.202011` | `259.720089` | `no` | `2.361340` | `no` |
| `z3` | `l3` | `1` | `0.028091` | `0.781590` | `sí` | `0.062856` | `no` |
| `z3` | `l2` | `2` | `1.202014` | `59.143064` | `no` | `2.361343` | `no` |
| `z3` | `l5` | `3` | `1.272515` | `125.829227` | `no` | `2.408343` | `no` |
| `z4` | `l5` | `1` | `0.153711` | `4.259880` | `sí` | `0.342988` | `no` |
| `z4` | `l4` | `2` | `0.647975` | `1.187010` | `sí` | `0.499003` | `no` |
| `z4` | `l2` | `3` | `1.210804` | `320.288043` | `no` | `2.367203` | `no` |
| `z5` | `l2` | `1` | `0.148207` | `221.920701` | `no` | `1.658804` | `sí` |
| `z5` | `l5` | `2` | `1.077806` | `0.905767` | `sí` | `0.769677` | `no` |
| `z5` | `l3` | `3` | `1.182447` | `91.990333` | `no` | `2.348298` | `no` |
| `z6` | `l3` | `1` | `0.292309` | `407.711254` | `no` | `1.754873` | `no` |
| `z6` | `l1` | `2` | `1.099865` | `757.756306` | `no` | `2.293243` | `no` |
| `z6` | `l2` | `3` | `1.130138` | `620.999295` | `no` | `2.313425` | `no` |

El alias perceptual deliberado es `z5-l2`:

```text
distancia de descriptor:
0.148206610

Mahalanobis:
221.920701420

umbral:
9.21

resultado:
rechazado geométricamente
```

#### Matriz de costes tras el gating

`∞` representa un candidato geométricamente incompatible.

| Observación | `l0` | `l1` | `l2` | `l3` | `l4` | `l5` |
|---|---:|---:|---:|---:|---:|---:|
| `z0` | `0.027576` | `∞` | `∞` | `∞` | `∞` | `∞` |
| `z1` | `∞` | `0.024503` | `∞` | `∞` | `∞` | `∞` |
| `z2` | `∞` | `∞` | `0.069105` | `∞` | `∞` | `∞` |
| `z3` | `∞` | `∞` | `∞` | `0.062856` | `∞` | `∞` |
| `z4` | `∞` | `∞` | `∞` | `∞` | `0.499003` | `0.342988` |
| `z5` | `∞` | `∞` | `∞` | `∞` | `∞` | `0.769677` |
| `z6` | `∞` | `∞` | `∞` | `∞` | `∞` | `∞` |

#### Matching independiente y global

| Observación | Real | Vecino independiente | Matching global | Estado final |
|---|---|---|---|---|
| `z0` | `l0` | `l0` | `l0` | `correct` |
| `z1` | `l1` | `l1` | `l1` | `correct` |
| `z2` | `l2` | `l2` | `l2` | `correct` |
| `z3` | `l3` | `l3` | `l3` | `correct` |
| `z4` | `l4` | `l5` | `l4` | `doubtful` |
| `z5` | `l5` | `l5` | `l5` | `correct` |
| `z6` | `nueva` | `nula` | `nula` | `new` |

El vecino independiente reutiliza `l5`:

```text
z4 → l5
z5 → l5
```

El matching global impone una asignación uno-a-uno:

```text
z4 → l4
z5 → l5
```

La asociación `z4-l4` es correcta, pero se conserva como dudosa y no se convierte en factor.

#### Decisiones finales

| Observación | Landmark | Estado | Aceptada | Verdad |
|---|---|---|:---:|---|
| `z0` | `l0` | `correct` | `sí` | `l0` |
| `z1` | `l1` | `correct` | `sí` | `l1` |
| `z2` | `l2` | `correct` | `sí` | `l2` |
| `z3` | `l3` | `correct` | `sí` | `l3` |
| `z4` | `l4` | `doubtful` | `no` | `l4` |
| `z5` | `l5` | `correct` | `sí` | `l5` |
| `z6` | `nula` | `new` | `no` | `nueva` |

#### RANSAC

| Par | Error | Clasificación |
|---|---:|---|
| `z0-l0` | `0.056258613 m` | `inlier` |
| `z1-l1` | `0.128251711 m` | `inlier` |
| `z2-l2` | `0.081126635 m` | `inlier` |
| `z3-l3` | `0.123474520 m` | `inlier` |
| `z4-l4` | `0.108677012 m` | `inlier` |
| `z5-l2` | `5.025492294 m` | `outlier` |
| `z6-l5` | `2.509691854 m` | `outlier` |

```text
hipótesis mínimas:
21

inliers:
5

outliers:
2

proporción de inliers:
0.714285714

RMSE:
0.103200498 m

aceptada:
sí
```

Los outliers son `z5-l2` y `z6-l5`.

#### Efecto del falso factor

```text
Mahalanobis del falso factor:
663.487518714

peso de Huber:
0.097056277

desplazamiento sin robustez:
0.260579180 m

cambio angular sin robustez:
7.425044385°

desplazamiento con Huber:
0.029505837 m

cambio angular con Huber:
0.842302329°
```

Huber reduce el daño, pero no convierte una asociación falsa en correcta.

#### Grafos creados

```text
grafo bipartito de candidatos:
13 nodos
21 aristas

grafo de factores:
7 nodos
5 aristas
```

El grafo de factores solo contiene las cinco asociaciones aceptadas:

```text
x0-l0
x0-l1
x0-l2
x0-l3
x0-l5
```

#### Métricas

| Métrica | Resultado |
|---|---:|
| Verdaderos positivos | `5` |
| Falsos positivos | `0` |
| Falsos negativos | `1` |
| Precision | `1.000000000` |
| Recall | `0.833333333` |
| F1 | `0.909090909` |
| Exactitud usando solo descriptor | `0.666666667` |
| Exactitud del vecino independiente | `0.833333333` |
| Duplicidades del vecino independiente | `1` |
| Duplicidades del matching global | `0` |

#### Resumen validado

```text
landmarks:
6

observaciones:
7

candidatos visuales:
21

candidatos tras gating:
7

aceptadas:
5

dudosas:
1

nuevas:
1

falsas aceptadas:
0

factores creados:
5

estados de la demostración:
118
```

La idea central es:

```text
el descriptor propone

Mahalanobis filtra

el matching global evita duplicidades

RANSAC verifica el conjunto

solo las asociaciones fiables
se convierten en factores
```

---

### 6.6.46. Resultado visual

![Asociación de datos: candidatos, gating, matching y verificación](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/06_asociacion_datos.png)

La figura muestra:

- la pose y los landmarks conocidos;
- las observaciones con ruido;
- el grafo bipartito de candidatos;
- los candidatos que superan o fallan el gate;
- la matriz de costes;
- la duplicidad del vecino independiente;
- el matching global uno-a-uno;
- la asociación dudosa `z4-l4`;
- el alias perceptual falso `z5-l2`;
- los inliers y outliers de RANSAC;
- las asociaciones que finalmente se convierten en factores.

El alias `z5-l2` parece correcto por apariencia, pero su Mahalanobis es muy superior al umbral.

La imagen deja claro que:

```text
la apariencia genera hipótesis

la geometría rechaza incompatibilidades

el matching resuelve conflictos

RANSAC comprueba la coherencia conjunta
```

---

### 6.6.47. Vídeo o demostración visual

[06_asociacion_datos.webm](https://github.com/user-attachments/assets/ec45dcc6-9c0a-4206-b697-56dcc5d69864)

El vídeo graba toda la demostración de principio a fin.

La secuencia muestra:

1. la aparición de los seis landmarks;
2. la creación de las siete observaciones;
3. la generación progresiva de los 21 candidatos visuales;
4. la evaluación de la innovación;
5. el cálculo de Mahalanobis;
6. la eliminación de candidatos fuera del gate;
7. la construcción fila a fila de la matriz de costes;
8. el vecino más cercano independiente;
9. la duplicidad `z4-l5` y `z5-l5`;
10. el matching global uno-a-uno;
11. la asociación dudosa `z4-l4`;
12. el alias perceptual `z5-l2`;
13. las 21 hipótesis mínimas de RANSAC;
14. la clasificación de cinco inliers y dos outliers;
15. las cinco asociaciones aceptadas;
16. la observación nueva `z6`;
17. el efecto de añadir el falso factor;
18. la comparación con Huber;
19. las métricas de precision, recall y F1.

Durante el alias perceptual aparecen:

```text
distancia de descriptor:
0.148207

Mahalanobis:
221.920701

decisión:
rechazado
```

Durante RANSAC aparecen:

```text
5 inliers

2 outliers

RMSE:
0.103200 m
```

Durante el análisis del falso factor aparecen:

```text
desplazamiento sin robustez:
0.260579 m

desplazamiento con Huber:
0.029506 m
```

El mensaje final es:

```text
el descriptor propone

el gate filtra

el matching resuelve

la geometría verifica

solo las asociaciones fiables
deben convertirse en aristas
```

---

### 6.6.48. Resumen rápido

- La asociación decide qué entidad produjo una observación.
- Detectar no significa identificar.
- Una observación puede asociarse a un landmark.
- También puede quedar sin asociación.
- Puede crear un landmark nuevo.
- Una asociación correcta añade información.
- Una asociación falsa añade una restricción inexistente.
- Una asociación dudosa debe conservar su ambigüedad.
- Los descriptores miden parecido.
- El parecido no garantiza identidad.
- La geometría predice la observación.
- La innovación compara medición y predicción.
- La covarianza de innovación incluye pose, landmark y sensor.
- Mahalanobis normaliza la discrepancia.
- El gating elimina candidatos imposibles.
- Un gate pequeño pierde matches.
- Un gate grande admite más falsos candidatos.
- El vecino más cercano es una aproximación local.
- El vecino Mahalanobis considera incertidumbre.
- El coste puede combinar apariencia y geometría.
- Una matriz de costes representa todas las opciones.
- El matching bipartito resuelve asociaciones globales.
- Las restricciones uno-a-uno evitan duplicidades.
- El algoritmo húngaro minimiza el coste global.
- Las asignaciones nulas representan rechazo o novedad.
- El ratio detecta candidatos poco distintivos.
- El match mutuo refuerza correspondencias.
- La consistencia temporal utiliza historial.
- La consistencia conjunta evalúa grupos.
- RANSAC verifica un modelo geométrico.
- Los inliers apoyan la hipótesis.
- Los outliers se rechazan.
- La geometría epipolar verifica matches 2D-2D.
- PnP verifica observaciones 2D-3D.
- El error de reproyección mide compatibilidad visual.
- ICP alterna asociación y estimación.
- Scan matching depende de correspondencias geométricas.
- Loop closure es asociación de lugares.
- El aliasing perceptual produce falsos candidatos.
- Una asociación falsa puede deformar el mapa.
- Una asociación perdida reduce información.
- Precision mide la calidad de las aceptadas.
- Recall mide cuántas correctas se recuperan.
- F1 equilibra precision y recall.
- Las asociaciones pueden tratarse probabilísticamente.
- JPDA distribuye probabilidad entre candidatos.
- MHT conserva varias historias.
- Los kernels robustos limitan outliers.
- La robustez no sustituye la verificación.
- Solo las asociaciones verificadas deben crear factores.

---

### 6.6.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa la asociación dentro del front-end |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Las asociaciones verificadas originan restricciones |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Un cierre de ciclo es una asociación global de lugares |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam) | Define las entidades que deben asociarse |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-error-de-observaci%C3%B3n-pose-landmark) | Proporciona la innovación geométrica |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Una asociación aceptada crea un factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la compatibilidad medida-predicción |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Convierte residuos en costes |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Permite calcular Mahalanobis y gates |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Utiliza los factores derivados de asociaciones |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Propaga incertidumbre a la observación |
| ORB-SLAM3 | Asocia características, keyframes y puntos del mapa |
| OpenCV | Ofrece detectores, descriptores, matchers, PnP y RANSAC |
| Matching de descriptores | Genera candidatos visuales |
| Distancia de Hamming | Compara descriptores binarios |
| Ratio test | Rechaza matches ambiguos |
| Cross-check | Exige correspondencia mutua |
| Geometría epipolar | Verifica correspondencias entre imágenes |
| PnP | Estima pose a partir de matches 2D-3D |
| RANSAC | Rechaza correspondencias geométricamente incompatibles |
| ICP | Alterna asociación de puntos y estimación de transformación |
| Scan matching | Asocia estructuras entre escaneos |
| LiDAR SLAM | Utiliza puntos, líneas, planos y reflectores |
| Radar SLAM | Trabaja con detecciones ruidosas y ambiguas |
| AprilTags | Simplifican la identidad mediante códigos |
| Optical flow | Mantiene asociaciones temporales |
| Mapas semánticos | Añaden clase y contexto |
| Seguimiento multiobjeto | Utiliza asignación, JPDA y MHT |
| Algoritmo húngaro | Resuelve matching uno-a-uno |
| Mahalanobis | Mide compatibilidad normalizada |
| JCBB | Evalúa compatibilidad conjunta |
| Kernels robustos | Limitan el efecto de asociaciones incorrectas |
| Matriz de confusión | Evalúa verdaderos y falsos matches |
| Precision, recall y F1 | Resumen la calidad de la asociación |

---

### 6.6.50. Siguiente lectura recomendada

Después de comprender la asociación de datos, la continuidad natural es:

```text
observación
→ candidatos

candidatos
→ gating

gating
→ matching

matching
→ verificación geométrica

verificación
→ asociación aceptada

asociación
→ factor del grafo

factores
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **RANSAC y estimación robusta**  
   Para verificar correspondencias con modelos geométricos.

2. **Geometría epipolar**  
   Para comprobar matches entre dos imágenes.

3. **PnP**  
   Para estimar una pose a partir de asociaciones 2D-3D.

4. **ICP y scan matching**  
   Para estudiar asociaciones entre nubes de puntos.

5. **Asociación probabilística**  
   Para conservar incertidumbre de identidad.

6. **JPDA y MHT**  
   Para seguimiento con múltiples candidatos.

7. **JCBB**  
   Para comprobar compatibilidad conjunta en SLAM.

8. **Loop closure robusto**  
   Para aplicar asociación global de lugares sin deformar el mapa.

> **Idea de continuidad:**  
> La asociación de datos decide qué observaciones representan la misma entidad física. Los descriptores y la proximidad generan candidatos, la incertidumbre elimina opciones incompatibles, el matching resuelve conflictos y la geometría verifica el resultado. Solo después de estas comprobaciones una correspondencia debe convertirse en una arista del grafo. Esta separación entre propuesta y verificación es fundamental para evitar que una asociación falsa deforme toda la solución de SLAM.

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

Los mínimos cuadrados ordinarios funcionan bien cuando las mediciones son correctas y el ruido se aproxima al modelo previsto.

El problema aparece cuando una medición es falsa, una asociación de datos es incorrecta o un cierre de bucle conecta lugares diferentes.

En mínimos cuadrados, cada factor aporta un coste proporcional al cuadrado de su error:

```math
F_i
=
\frac{1}{2}
e_i^T
\Omega_i
e_i
```

Si definimos:

```math
s_i
=
e_i^T
\Omega_i
e_i
```

entonces:

```math
F_i
=
\frac{1}{2}s_i
```

El crecimiento cuadrático hace que un residuo grande tenga una influencia muy elevada.

```text
error pequeño:
coste pequeño

error doble:
coste cuatro veces mayor

error diez veces mayor:
coste cien veces mayor
```

Esta propiedad es útil cuando los residuos grandes son consecuencia de una mala estimación corregible.

Sin embargo, resulta peligrosa cuando el residuo pertenece a una medición falsa.

Una función robusta sustituye el coste cuadrático por:

```math
F_i
=
\rho(s_i)
```

donde:

```math
\rho
```

crece más lentamente para errores grandes.

La finalidad no es eliminar automáticamente las mediciones falsas.

La finalidad es:

```text
reducir su influencia

evitar que dominen la solución

permitir que las mediciones coherentes
determinen la estimación
```

```mermaid
flowchart LR
    M["Mediciones"]
    E["Residuos"]
    S["Error ponderado s"]
    Q["Coste cuadrático"]
    R["Coste robusto"]
    W["Peso robusto"]
    H["Hessiana y gradiente"]
    O["Optimización"]
    X["Estado corregido"]

    M --> E
    E --> S
    S --> Q
    S --> R
    R --> W
    W --> H
    H --> O
    O --> X

    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal"
```

La idea central es:

```text
mínimos cuadrados:
todos los residuos crecen cuadráticamente

función robusta:
los residuos pequeños conservan su peso

los residuos grandes reciben menos influencia
```

---

### 6.7.1. Qué problema resuelven las funciones robustas

En un problema ideal, todas las restricciones son correctas.

En un problema real pueden aparecer:

- asociaciones de datos falsas;
- cierres de bucle incorrectos;
- características visuales mal emparejadas;
- retornos espurios de LiDAR;
- objetos dinámicos;
- errores de calibración;
- fallos de sincronización;
- detecciones semánticas incorrectas;
- ruido no gaussiano;
- mediciones saturadas.

Una única arista falsa puede introducir un residuo mucho mayor que el resto.

Sin robustez, el optimizador puede deformar muchas variables para reducir ese único error.

---

### 6.7.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. explicar por qué el coste cuadrático es sensible a outliers;
2. distinguir ruido normal y medición falsa;
3. definir una función de pérdida robusta;
4. definir un M-estimador;
5. interpretar la función de influencia;
6. interpretar una función de peso;
7. relacionar pérdida, influencia y peso;
8. calcular un error de Mahalanobis;
9. distinguir residuo vectorial y norma escalar;
10. explicar el papel del parámetro de escala;
11. definir el kernel de Huber;
12. derivar su peso;
13. interpretar su región cuadrática;
14. interpretar su región lineal;
15. definir la pérdida de Cauchy;
16. definir la pérdida de Tukey;
17. definir Geman-McClure;
18. comparar kernels convexos y no convexos;
19. explicar IRLS;
20. ensamblar un sistema ponderado;
21. modificar Hessiana y gradiente;
22. distinguir peso estadístico y robusto;
23. explicar el blanqueado de residuos;
24. relacionar el umbral con la incertidumbre;
25. reconocer una elección incorrecta de escala;
26. distinguir hard rejection y downweighting;
27. interpretar el peso de un outlier;
28. explicar por qué robustez no corrige asociaciones;
29. comparar optimización normal y robusta;
30. analizar un falso loop closure;
31. interpretar curvas de penalización;
32. interpretar curvas de influencia;
33. interpretar curvas de peso;
34. explicar DCS;
35. explicar switchable constraints;
36. explicar max-mixtures;
37. relacionar robustez y asociación de datos;
38. relacionar robustez y RANSAC;
39. relacionar robustez y SLAM real;
40. reconocer problemas de convergencia;
41. explicar continuation o graduated non-convexity;
42. interpretar la energía total;
43. analizar costes por tipo de factor;
44. reconocer errores comunes;
45. preparar el código del apartado;
46. interpretar la figura comparativa;
47. planificar la animación;
48. definir métricas de evaluación;
49. conectar el tema con loop closure;
50. preparar la siguiente fase del temario.

---

### 6.7.3. Mínimos cuadrados ordinarios

El coste clásico es:

```math
F(Y)
=
\frac{1}{2}
\sum_i
e_i(Y)^T
\Omega_i
e_i(Y)
```

donde:

- $Y$ es el estado;
- $e_i$ es el residuo del factor;
- $\Omega_i$ es su matriz de información.

Si:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

el coste escalar del factor es:

```math
F_i
=
\frac{1}{2}r_i^2
```

---

### 6.7.4. Crecimiento cuadrático

La penalización cuadrática es:

```math
\rho_{\mathrm{LS}}(r)
=
\frac{1}{2}r^2
```

Ejemplo:

| Residuo normalizado | Coste |
|---:|---:|
| \(1\) | \(0.5\) |
| \(2\) | \(2\) |
| \(5\) | \(12.5\) |
| \(10\) | \(50\) |
| \(20\) | \(200\) |

Un único residuo de magnitud veinte puede superar el coste combinado de muchas mediciones correctas.

---

### 6.7.5. Ruido frente a outlier

El ruido ordinario representa una perturbación pequeña alrededor de la medición correcta.

Un outlier puede proceder de un mecanismo diferente.

```text
ruido:
misma correspondencia física
medición ligeramente perturbada

outlier:
correspondencia física incorrecta
o fallo del sensor
```

Una distribución gaussiana no describe bien ambos fenómenos a la vez.

---

### 6.7.6. Ejemplo de una arista falsa

Supongamos una trayectoria:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4
```

y una falsa restricción:

```text
x0 ───────────── x4
```

que afirma que:

```math
x_0
```

y:

```math
x_4
```

están próximos cuando en realidad no lo están.

El optimizador cuadrático puede doblar la trayectoria para satisfacer esa arista.

---

### 6.7.7. Qué es una función robusta

Una función robusta sustituye:

```math
\frac{1}{2}r^2
```

por:

```math
\rho(r)
```

o, según la implementación:

```math
\rho(s)
```

con:

```math
s=r^2
```

Es importante comprobar qué argumento espera cada biblioteca.

---

### 6.7.8. M-estimadores

Un M-estimador busca:

```math
Y^*
=
\arg\min_Y
\sum_i
\rho(r_i(Y))
```

La función:

```math
\rho
```

determina cuánto contribuye cada residuo.

Los mínimos cuadrados son un caso particular:

```math
\rho(r)
=
\frac{1}{2}r^2
```

---

### 6.7.9. Función de influencia

La función de influencia es:

```math
\psi(r)
=
\frac{d\rho(r)}{dr}
```

Indica cómo cambia el coste cuando aumenta el residuo.

Para mínimos cuadrados:

```math
\psi_{\mathrm{LS}}(r)
=
r
```

La influencia crece sin límite.

---

### 6.7.10. Función de peso

El peso robusto puede definirse como:

```math
w(r)
=
\frac{\psi(r)}{r}
```

para:

```math
r\neq0
```

En el origen se utiliza el límite correspondiente.

Para mínimos cuadrados:

```math
w_{\mathrm{LS}}(r)
=
1
```

Todos los factores conservan su peso completo.

---

### 6.7.11. Relación entre pérdida, influencia y peso

Las tres funciones describen aspectos diferentes.

```text
ρ(r):
penalización acumulada

ψ(r):
influencia instantánea

w(r):
factor multiplicativo aplicado
al sistema lineal
```

La relación es:

```math
\psi(r)
=
w(r)r
```

---

### 6.7.12. Residuo normalizado

La robustez debe aplicarse a un residuo escalado por su incertidumbre.

Para un residuo vectorial:

```math
e_i
```

se calcula:

```math
s_i
=
e_i^T
\Omega_i
e_i
```

y:

```math
r_i
=
\sqrt{s_i}
```

El valor:

```math
r_i
```

es adimensional si la covarianza y las unidades son coherentes.

---

### 6.7.13. Blanqueado del residuo

Si:

```math
\Omega_i
=
L_i^TL_i
```

el residuo blanqueado es:

```math
\tilde e_i
=
L_i e_i
```

Entonces:

```math
s_i
=
\tilde e_i^T\tilde e_i
```

y:

```math
r_i
=
\left\|
\tilde e_i
\right\|_2
```

La función robusta debe trabajar sobre esta discrepancia normalizada.

---

### 6.7.14. Peso estadístico y peso robusto

La matriz de información representa confianza estadística:

```math
\Omega_i
```

El peso robusto depende del residuo actual:

```math
w_i
```

La información efectiva puede escribirse como:

```math
\Omega_i^{\mathrm{ef}}
=
w_i\Omega_i
```

Ambos conceptos no son equivalentes.

---

### 6.7.15. Kernel de Huber

La pérdida de Huber es cuadrática cerca del origen y lineal para residuos grandes.

Para un umbral:

```math
\delta>0
```

se define:

```math
\rho_{\mathrm{Huber}}(r)
=
\begin{cases}
\frac{1}{2}r^2,
&
|r|\le\delta
\\
\delta
\left(
|r|-\frac{1}{2}\delta
\right),
&
|r|>\delta
\end{cases}
```

---

### 6.7.16. Influencia de Huber

La influencia es:

```math
\psi_{\mathrm{Huber}}(r)
=
\begin{cases}
r,
&
|r|\le\delta
\\
\delta\operatorname{sign}(r),
&
|r|>\delta
\end{cases}
```

La influencia queda limitada por:

```math
\delta
```

---

### 6.7.17. Peso de Huber

El peso es:

```math
w_{\mathrm{Huber}}(r)
=
\begin{cases}
1,
&
|r|\le\delta
\\
\frac{\delta}{|r|},
&
|r|>\delta
\end{cases}
```

Ejemplo con:

```math
\delta=2.5
```

| \(r\) | Peso |
|---:|---:|
| \(0.5\) | \(1\) |
| \(2\) | \(1\) |
| \(2.5\) | \(1\) |
| \(5\) | \(0.5\) |
| \(10\) | \(0.25\) |

---

### 6.7.18. Interpretación de Huber

Huber conserva mínimos cuadrados para residuos compatibles.

```text
residuo pequeño:
se considera ruido normal

residuo grande:
se considera potencialmente atípico
```

No elimina completamente el factor.

Reduce su influencia progresivamente.

---

### 6.7.19. Huber como función convexa

La pérdida de Huber es convexa.

Esto ofrece ventajas:

- comportamiento estable;
- ausencia de máximos locales creados por la pérdida;
- transición suave;
- optimización sencilla mediante IRLS.

Sin embargo, un outlier muy grande sigue teniendo influencia no nula.

---

### 6.7.20. Pérdida de Cauchy

Una forma común es:

```math
\rho_{\mathrm{Cauchy}}(r)
=
\frac{c^2}{2}
\log
\left(
1+\frac{r^2}{c^2}
\right)
```

La influencia es:

```math
\psi_{\mathrm{Cauchy}}(r)
=
\frac{r}
{1+r^2/c^2}
```

El peso es:

```math
w_{\mathrm{Cauchy}}(r)
=
\frac{1}
{1+r^2/c^2}
```

---

### 6.7.21. Interpretación de Cauchy

Para residuos grandes:

```math
w_{\mathrm{Cauchy}}(r)
\rightarrow0
```

La influencia disminuye.

Cauchy es más agresiva que Huber con outliers grandes.

También puede introducir mayor no linealidad.

---

### 6.7.22. Pérdida de Tukey

La pérdida biweight de Tukey tiene influencia nula fuera de un intervalo.

Para:

```math
|r|\le c
```

su peso es:

```math
w_{\mathrm{Tukey}}(r)
=
\left(
1-\frac{r^2}{c^2}
\right)^2
```

Para:

```math
|r|>c
```

se cumple:

```math
w_{\mathrm{Tukey}}(r)
=
0
```

---

### 6.7.23. Interpretación de Tukey

Tukey puede desconectar completamente un factor.

Esto resulta útil para outliers claros.

También puede ser peligroso:

- un factor correcto puede recibir peso cero;
- una inicialización mala puede eliminar información útil;
- la función es no convexa;
- aparecen más mínimos locales.

---

### 6.7.24. Geman-McClure

Una forma habitual es:

```math
\rho_{\mathrm{GM}}(r)
=
\frac{r^2}
{2\left(
1+r^2/c^2
\right)}
```

Su peso disminuye rápidamente para residuos grandes.

Es una función redescendente.

La influencia vuelve hacia cero cuando:

```math
|r|\rightarrow\infty
```

---

### 6.7.25. Funciones redescendentes

Una función es redescendente cuando:

```math
\psi(r)
\rightarrow0
```

para residuos muy grandes.

Ejemplos:

- Tukey;
- Cauchy;
- Geman-McClure.

Estas funciones pueden ignorar prácticamente un outlier extremo.

La contrapartida es una optimización más difícil.

---

### 6.7.26. Comparación conceptual de kernels

| Kernel | Cuadrático cerca de cero | Influencia limitada | Influencia tiende a cero | Convexo |
|---|:---:|:---:|:---:|:---:|
| Mínimos cuadrados | Sí | No | No | Sí |
| Huber | Sí | Sí | No | Sí |
| Cauchy | Sí | Sí | Sí | No globalmente |
| Tukey | Sí | Sí | Sí | No |
| Geman-McClure | Sí | Sí | Sí | No |

No existe un kernel universalmente mejor.

---

### 6.7.27. Parámetro de escala

Cada función robusta contiene un parámetro:

```math
\delta
```

o:

```math
c
```

Este parámetro define cuándo un residuo deja de considerarse normal.

```text
escala grande:
poca robustez

escala pequeña:
muchos factores pierden peso
```

---

### 6.7.28. Escala y unidades

El umbral debe aplicarse a residuos normalizados.

No es equivalente utilizar:

```text
2.5 metros

2.5 radianes

2.5 desviaciones típicas
```

La opción coherente suele ser trabajar sobre:

```math
r
=
\sqrt{e^T\Omega e}
```

---

### 6.7.29. Elección del umbral

El umbral depende de:

- modelo de ruido;
- dimensión del residuo;
- calidad de la inicialización;
- cantidad esperada de outliers;
- tipo de sensor;
- objetivo de precisión y recall;
- kernel elegido.

No debe seleccionarse únicamente para obtener una figura visualmente agradable.

---

### 6.7.30. IRLS

IRLS significa *Iteratively Reweighted Least Squares*.

La idea es convertir el problema robusto en una secuencia de mínimos cuadrados ponderados.

En cada iteración:

1. se calculan residuos;
2. se calculan errores normalizados;
3. se calculan pesos robustos;
4. se ensambla el sistema ponderado;
5. se resuelve el incremento;
6. se actualiza el estado;
7. se repite.

---

### 6.7.31. Sistema lineal robusto

La linealización de un factor es:

```math
e_i(Y\oplus\Delta Y)
\approx
e_i
+
J_i\Delta Y
```

Con peso robusto:

```math
\tilde\Omega_i
=
w_i\Omega_i
```

La Hessiana aproximada es:

```math
H
=
\sum_i
J_i^T
\tilde\Omega_i
J_i
```

El gradiente es:

```math
g
=
\sum_i
J_i^T
\tilde\Omega_i
e_i
```

---

### 6.7.32. Actualización de pesos

Los pesos dependen del estado actual.

```math
w_i
=
w
\left(
r_i(Y)
\right)
```

Después de actualizar el estado, los residuos cambian.

Por tanto, los pesos deben recalcularse.

No son constantes del problema.

---

### 6.7.33. Coste mostrado y sistema resuelto

Conviene distinguir:

```text
coste cuadrático original

coste robusto real

coste del sistema ponderado local
```

No siempre son numéricamente idénticos.

La aceptación de un paso debe evaluarse con el objetivo robusto que realmente se desea minimizar.

---

### 6.7.34. Hard rejection

Otra estrategia es descartar factores cuando:

```math
r_i>\tau
```

Esto equivale a un peso binario:

```math
w_i
=
\begin{cases}
1,&r_i\le\tau\\
0,&r_i>\tau
\end{cases}
```

Es sencillo, pero discontinuo.

Un factor situado cerca del umbral puede alternar entre activo e inactivo.

---

### 6.7.35. Robustez frente a rechazo previo

La robustez y el rechazo previo cumplen funciones diferentes.

```text
asociación de datos:
intenta evitar factores falsos

RANSAC:
verifica correspondencias antes de optimizar

kernel robusto:
limita factores atípicos que permanecen
```

La mejor práctica suele combinar las tres capas.

---

### 6.7.36. Robustez no corrige la identidad

Una función robusta no descubre que:

```math
z_k
```

debería conectarse a:

```math
l_m
```

en lugar de:

```math
l_j
```

Solo reduce el efecto de la arista existente.

```text
factor falso:
sigue siendo falso

peso pequeño:
solo reduce el daño
```

---

### 6.7.37. Loop closure falso

Un falso cierre de bucle suele tener gran alcance.

Conecta regiones separadas del grafo.

Aunque su peso robusto disminuya, puede alterar:

- orientación global;
- escala local;
- forma de la trayectoria;
- posiciones de landmarks;
- otros residuos.

Por ello, los cierres de bucle necesitan verificación geométrica fuerte.

---

### 6.7.38. Asociación falsa pose-landmark

Una observación conectada al landmark equivocado puede producir un residuo elevado.

Con Huber:

```math
w
=
\frac{\delta}{r}
```

si:

```math
r>\delta
```

El factor sigue contribuyendo, pero con menor información efectiva.

---

### 6.7.39. Objetos dinámicos

Un objeto móvil puede generar observaciones coherentes durante varios instantes y después convertirse en outlier respecto a un mapa estático.

Las funciones robustas pueden reducir su influencia.

Sin embargo, un modelo explícito de objetos dinámicos suele ser preferible.

---

### 6.7.40. Switchable constraints

Las *switchable constraints* introducen una variable adicional:

```math
s_i
```

que controla la activación del factor.

El residuo puede convertirse en:

```math
s_i e_i
```

y se añade un prior que favorece:

```math
s_i\approx1
```

Si el factor es incompatible, la optimización puede llevar:

```math
s_i\rightarrow0
```

---

### 6.7.41. Dynamic Covariance Scaling

DCS modifica dinámicamente la información del factor según su error.

La idea es:

```text
residuo pequeño:
información casi original

residuo grande:
información reducida
```

Está especialmente relacionado con restricciones falsas en pose graph SLAM.

---

### 6.7.42. Max-mixtures

Un modelo max-mixture representa varias hipótesis de ruido.

Por ejemplo:

```text
hipótesis inlier:
covarianza pequeña

hipótesis outlier:
covarianza grande
```

La optimización selecciona la componente que explica mejor el residuo.

Es una alternativa probabilística a un único kernel.

---

### 6.7.43. Graduated non-convexity

Las pérdidas no convexas pueden ser difíciles desde una mala inicialización.

Una estrategia es comenzar con una función más suave o convexa y aumentar gradualmente la robustez.

```text
inicio:
problema fácil

iteraciones posteriores:
penalización más selectiva
```

Esto se conoce como *graduated non-convexity* o continuación.

---

### 6.7.44. Errores comunes

#### Aplicar robustez al residuo sin normalizar

Las unidades dominan el peso.

#### Confundir \(r\) con \(r^2\)

Una implementación puede esperar norma y otra error cuadrático.

#### Utilizar el mismo umbral para factores diferentes

Odometría, reproyección y rango-rumbo tienen escalas distintas.

#### Multiplicar dos veces por la información

Se sobrepondera el factor.

#### Aplicar el peso solo al coste

También debe afectar Hessiana y gradiente.

#### Aplicar el peso solo a la Hessiana

El sistema deja de corresponder al objetivo.

#### No recalcular pesos

IRLS requiere actualizar pesos tras cambiar el estado.

#### Usar el residuo crudo en lugar del Mahalanobis

No se tiene en cuenta la covarianza.

#### Elegir un umbral demasiado grande

La solución se aproxima a mínimos cuadrados ordinarios.

#### Elegir un umbral demasiado pequeño

Incluso los inliers pierden peso.

#### Usar una pérdida redescendente con mala inicialización

Factores correctos pueden desconectarse prematuramente.

#### Confiar en Huber para resolver asociaciones

El kernel no cambia la identidad del factor.

#### No verificar loop closures

Un cierre falso puede conservar influencia suficiente para deformar el mapa.

#### No separar coste por tipo de factor

No se identifica qué familia domina la solución.

#### Comparar únicamente el coste robusto final

También deben medirse errores de trayectoria y mapa.

#### No mostrar los pesos finales

Se pierde información sobre qué factores fueron considerados atípicos.

#### No comprobar el rango de los pesos

Los pesos deben ser finitos y no negativos.

#### Permitir pesos mayores que uno sin intención

Algunas convenciones pueden amplificar factores.

#### No validar continuidad en el umbral

La pérdida y su derivada deben coincidir en la transición.

#### Utilizar grados en una covarianza angular expresada en radianes

La escala robusta queda distorsionada.

#### No revisar la matriz de información

Una covarianza irreal puede hacer que un inlier parezca outlier.

#### No utilizar damping

La combinación de robustez y no linealidad puede requerir Levenberg-Marquardt.

#### Aceptar pasos usando el coste cuadrático

La optimización robusta debe comparar el objetivo robusto.

#### No conservar la solución no robusta

La comparación ayuda a entender el efecto real del kernel.

#### Usar una sola medición falsa demasiado obvia

El ejemplo debe mostrar un caso que realmente deforme la solución no robusta.

#### Ocultar el falso factor en la visualización

Debe distinguirse claramente del resto.

#### Dibujar únicamente la trayectoria final

También conviene mostrar residuos, pesos y curvas de penalización.

#### Confundir robustez con regularización

La regularización limita el estado; la robustez limita la influencia de residuos.

#### No comprobar simetría de la Hessiana

El sistema ponderado debe conservar su estructura.

#### No comprobar convergencia

Una pérdida robusta no garantiza convergencia automática.

---

### 6.7.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `07_funciones_robustas.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/07_funciones_robustas.py)

El script construye un ejemplo determinista para comparar:

```text
referencia limpia:
grafo sin la arista falsa

mínimos cuadrados:
grafo completo con peso unitario

optimización robusta:
grafo completo con kernel de Huber
```

El pose graph contiene:

```text
16 poses

15 factores de odometría

1 prior

1 cierre de bucle correcto

1 cierre de bucle falso

18 factores totales

48 variables escalares
```

Su estructura conceptual es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x15
│                       │
└── cierre correcto ────┘

x3 ─── cierre falso ─── x11
```

El cierre falso afirma que dos poses lejanas están casi coincidiendo:

```math
z_{\mathrm{falso}}
=
\begin{bmatrix}
0.18\ \mathrm{m}\\
-0.12\ \mathrm{m}\\
1.5^\circ
\end{bmatrix}
```

El coste cuadrático utiliza:

```math
F_{\mathrm{LS}}
=
\frac{1}{2}
\sum_i r_i^2
```

donde:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

La optimización robusta utiliza Huber:

```math
\rho_{\mathrm{Huber}}(r)
=
\begin{cases}
\frac{1}{2}r^2,
&
|r|\le\delta
\\
\delta
\left(
|r|-\frac{1}{2}\delta
\right),
&
|r|>\delta
\end{cases}
```

con:

```math
\delta=1
```

El peso IRLS es:

```math
w_{\mathrm{Huber}}(r)
=
\begin{cases}
1,
&
|r|\le\delta
\\
\frac{\delta}{|r|},
&
|r|>\delta
\end{cases}
```

Los parámetros deterministas del ejemplo son:

```python
INDICE_FALSO_DESTINO = 11
EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 35
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER = 1.0
ESCALA_KERNEL = 1.0

SIGMAS_PRIOR = np.array([0.015, 0.015, np.deg2rad(0.30)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.085, 0.075, np.deg2rad(1.8)], dtype=float)
SIGMAS_LOOP_CORRECTO = np.array([0.045, 0.045, np.deg2rad(0.75)], dtype=float)
SIGMAS_LOOP_FALSO = np.array([0.040, 0.040, np.deg2rad(0.65)], dtype=float)

SESGO_ESCALA = 1.012
SESGO_LATERAL = 0.007
SESGO_ANGULAR_GRADOS = 0.28


```

No se utilizan números aleatorios.

---

### Funciones utilizadas

Las siguientes funciones pertenecen al script principal.

No se incluyen las funciones destinadas únicamente a construir estados de la demostración ni el punto de entrada que lanza la representación.


### 6.7.45.1. Operaciones en $SE(2)$


Este bloque define la geometría utilizada para componer poses, invertir transformaciones, calcular movimientos relativos y aplicar incrementos locales.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validar pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validar trayectoria

Valida una colección de poses con forma (N, 3).

```python
def validar_trayectoria(trayectoria, nombre="trayectoria"):
    """Valida una colección de poses con forma (N, 3)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if len(trayectoria) < 2:
        raise ValueError(f"{nombre} debe contener al menos dos poses.")
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = trayectoria.copy()
    resultado[:, 2] = np.array(
        [normalizar_angulo(valor) for valor in resultado[:, 2]],
        dtype=float,
    )
    return resultado
```

#### Conversión de pose a matriz de $SE(2)$

Convierte una pose 2D en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en una pose.

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

#### Composición de poses en $SE(2)$

Calcula pose_a ⊕ pose_b.

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

#### Inversión de una pose

Calcula la transformación inversa de una pose.

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

#### Movimiento relativo entre dos poses

Calcula pose_origen⁻¹ ⊕ pose_destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

#### Aplicación de un incremento local

Aplica una perturbación local por la derecha.

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica una perturbación local por la derecha."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento"),
    )
```

### 6.7.45.2. Covarianzas, trayectoria y mediciones


Estas funciones crean la trayectoria real, generan una odometría con deriva determinista y producen los cierres correcto y falso.

#### Creación de una covarianza diagonal

Crea una covarianza diagonal a partir de desviaciones estándar.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (3,):
        raise ValueError("Se requieren tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Cálculo de la matriz de información

Valida e invierte una covarianza 3x3.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una covarianza 3x3."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma 3x3.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Creación de la trayectoria real

Crea una trayectoria cerrada suave para comparar los optimizadores.

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria cerrada suave para comparar los optimizadores."""

    numero_poses = int(numero_poses)
    if numero_poses < 10:
        raise ValueError("Se requieren al menos diez poses.")

    parametro = np.linspace(
        0.0,
        2.0 * np.pi,
        numero_poses,
        endpoint=False,
        dtype=float,
    )
    x = 4.7 * np.cos(parametro) + 0.42 * np.cos(2.0 * parametro)
    y = 3.25 * np.sin(parametro) - 0.22 * np.sin(2.0 * parametro)

    x -= x[0]
    y -= y[0]

    dx = -4.7 * np.sin(parametro) - 0.84 * np.sin(2.0 * parametro)
    dy = 3.25 * np.cos(parametro) - 0.44 * np.cos(2.0 * parametro)
    theta = np.arctan2(dy, dx)

    trayectoria = np.column_stack((x, y, theta))
    return validar_trayectoria(trayectoria, "trayectoria real")
```

#### Creación de las mediciones de odometría

Genera odometría determinista con deriva suave.

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva suave."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.003 * np.sin(0.47 * indice)
        error_longitudinal = 0.005 * np.cos(0.31 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.73 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS + 0.10 * np.sin(0.57 * indice)
        )

        medida = ideal.copy()
        medida[0] = escala * ideal[0] + error_longitudinal
        medida[1] = escala * ideal[1] + error_lateral
        medida[2] = normalizar_angulo(ideal[2] + error_angular)

        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": validar_trayectoria(np.asarray(ideales), "odometría ideal"),
        "measured": validar_trayectoria(np.asarray(medidas), "odometría medida"),
    }
```

#### Integración de la odometría

Integra una secuencia de movimientos relativos.

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de movimientos relativos."""

    pose_actual = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")
    poses = [pose_actual.copy()]

    for medicion in mediciones:
        pose_actual = componer_poses_se2(pose_actual, medicion)
        poses.append(pose_actual.copy())

    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

#### Medición del cierre correcto

Crea el cierre correcto entre la última y la primera pose.

```python
def crear_medicion_cierre_correcto(trayectoria_real):
    """Crea el cierre correcto entre la última y la primera pose."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    medicion = calcular_movimiento_relativo(
        trayectoria_real[-1],
        trayectoria_real[0],
    )
    ruido = np.array([0.010, -0.008, np.deg2rad(0.18)], dtype=float)
    return componer_poses_se2(medicion, ruido)
```

#### Medición del cierre falso

Crea una medición falsa que afirma que dos poses lejanas coinciden.

```python
def crear_medicion_cierre_falso():
    """Crea una medición falsa que afirma que dos poses lejanas coinciden."""

    return np.array([0.18, -0.12, np.deg2rad(1.5)], dtype=float)
```

### 6.7.45.3. Creación y gestión del pose graph


Este bloque crea los nodos y factores del grafo.

El prior se guarda como factor unario.

La odometría y los cierres se almacenan como aristas con medición, covarianza, información y metadatos.

#### Creación del pose graph

Crea el pose graph con prior, odometría y dos cierres.

```python
def crear_pose_graph_robusto(
    trayectoria_real,
    odometria,
    estimacion_inicial,
    incluir_factor_falso=True,
):
    """Crea el pose graph con prior, odometría y dos cierres."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    estimacion_inicial = validar_trayectoria(
        estimacion_inicial,
        "estimación inicial",
    )
    odometria = validar_trayectoria(odometria, "odometría")

    if len(odometria) != len(trayectoria_real) - 1:
        raise ValueError("La odometría debe conectar poses consecutivas.")

    graph = nx.Graph()
    variable_order = [f"x{indice}" for indice in range(len(trayectoria_real))]

    for indice, nombre in enumerate(variable_order):
        graph.add_node(
            nombre,
            node_type="pose",
            index=indice,
            true_pose=trayectoria_real[indice].copy(),
            initial_estimate=estimacion_inicial[indice].copy(),
            estimate=estimacion_inicial[indice].copy(),
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    graph.graph["prior"] = {
        "factor_name": "prior_x0",
        "factor_type": "prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior,
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    factor_order = []
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)
    info_odom = calcular_matriz_informacion(cov_odom)

    for indice, medicion in enumerate(odometria, start=1):
        origen = f"x{indice - 1}"
        destino = f"x{indice}"
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            origen,
            destino,
            factor_name=nombre,
            factor_type="odometry",
            variables=(origen, destino),
            measurement=medicion.copy(),
            covariance=cov_odom.copy(),
            information=info_odom.copy(),
            robust_kernel=None,
            is_false=False,
        )
        factor_order.append(nombre)

    cov_correcto = crear_covarianza_diagonal(SIGMAS_LOOP_CORRECTO)
    nombre_correcto = f"loop_{len(trayectoria_real) - 1}_0_correcto"
    graph.add_edge(
        f"x{len(trayectoria_real) - 1}",
        "x0",
        factor_name=nombre_correcto,
        factor_type="loop_correct",
        variables=(f"x{len(trayectoria_real) - 1}", "x0"),
        measurement=crear_medicion_cierre_correcto(trayectoria_real),
        covariance=cov_correcto.copy(),
        information=calcular_matriz_informacion(cov_correcto),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER},
        is_false=False,
    )
    factor_order.append(nombre_correcto)

    nombre_falso = None
    if incluir_factor_falso:
        cov_falso = crear_covarianza_diagonal(SIGMAS_LOOP_FALSO)
        nombre_falso = (
            f"loop_{INDICE_FALSO_ORIGEN}_{INDICE_FALSO_DESTINO}_falso"
        )
        graph.add_edge(
            f"x{INDICE_FALSO_ORIGEN}",
            f"x{INDICE_FALSO_DESTINO}",
            factor_name=nombre_falso,
            factor_type="loop_false",
            variables=(
                f"x{INDICE_FALSO_ORIGEN}",
                f"x{INDICE_FALSO_DESTINO}",
            ),
            measurement=crear_medicion_cierre_falso(),
            covariance=cov_falso.copy(),
            information=calcular_matriz_informacion(cov_falso),
            robust_kernel={"type": "huber", "delta": DELTA_HUBER},
            is_false=True,
        )
        factor_order.append(nombre_falso)

    graph.graph.update(
        {
            "name": "pose_graph_funciones_robustas",
            "variable_order": variable_order,
            "factor_order": factor_order,
            "correct_loop_factor_name": nombre_correcto,
            "false_loop_factor_name": nombre_falso,
            "state_dimension": 3 * len(variable_order),
            "description": "Pose graph con cierre correcto y cierre falso",
        }
    )
    return graph
```

#### Extracción del estado del grafo

Extrae las poses en el orden global del estado.

```python
def obtener_estimaciones(graph, atributo="estimate"):
    """Extrae las poses en el orden global del estado."""

    return np.asarray(
        [
            validar_pose(graph.nodes[nombre][atributo], nombre)
            for nombre in graph.graph["variable_order"]
        ],
        dtype=float,
    )
```

#### Actualización de las estimaciones

Copia una trayectoria al atributo estimate de cada nodo.

```python
def actualizar_estimaciones_grafo(graph, poses):
    """Copia una trayectoria al atributo estimate de cada nodo."""

    poses = validar_trayectoria(poses, "poses")
    if len(poses) != len(graph.graph["variable_order"]):
        raise ValueError("El número de poses no coincide con el grafo.")
    for nombre, pose in zip(graph.graph["variable_order"], poses):
        graph.nodes[nombre]["estimate"] = pose.copy()
```

#### Recuperación de un factor

Recupera un factor por su nombre estable.

```python
def obtener_factor(graph, factor_name):
    """Recupera un factor por su nombre estable."""

    if factor_name == "prior_x0":
        return dict(graph.graph["prior"])

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("factor_name") == factor_name:
            factor = dict(datos)
            factor["origin"] = origen
            factor["target"] = destino
            return factor

    raise KeyError(f"No existe el factor {factor_name!r}.")
```

### 6.7.45.4. Pérdidas, influencias y pesos


Se comparan cinco modelos:

```text
mínimos cuadrados

Huber

Cauchy

Tukey

Geman-McClure
```

Para cada uno se calculan pérdida, influencia y peso.

#### Norma de Mahalanobis

Calcula sqrt(eᵀ Ω e).

```python
def calcular_norma_mahalanobis(residuo, informacion):
    """Calcula sqrt(eᵀ Ω e)."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (3,):
        raise ValueError("El residuo debe tener tres componentes.")
    if informacion.shape != (3, 3):
        raise ValueError("La información debe tener forma 3x3.")
    valor = float(residuo.T @ informacion @ residuo)
    return float(np.sqrt(max(valor, 0.0)))
```

#### Pérdida cuadrática

Calcula ρ(r)=r²/2.

```python
def calcular_perdida_cuadratica(r):
    """Calcula ρ(r)=r²/2."""

    r = np.asarray(r, dtype=float)
    return 0.5 * r**2
```

#### Influencia cuadrática

Calcula ψ(r)=r para mínimos cuadrados.

```python
def calcular_influencia_cuadratica(r):
    """Calcula ψ(r)=r para mínimos cuadrados."""

    return np.asarray(r, dtype=float)
```

#### Peso cuadrático

Devuelve peso unitario para mínimos cuadrados.

```python
def calcular_peso_cuadratico(r):
    """Devuelve peso unitario para mínimos cuadrados."""

    return np.ones_like(np.asarray(r, dtype=float), dtype=float)
```

#### Pérdida de Huber

Calcula la pérdida de Huber sobre una norma no negativa.

```python
def calcular_perdida_huber(r, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber sobre una norma no negativa."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    if delta <= 0.0 or not np.isfinite(delta):
        raise ValueError("delta debe ser positivo y finito.")
    absoluto = np.abs(r)
    return np.where(
        absoluto <= delta,
        0.5 * absoluto**2,
        delta * (absoluto - 0.5 * delta),
    )
```

#### Influencia de Huber

Calcula la influencia limitada de Huber.

```python
def calcular_influencia_huber(r, delta=DELTA_HUBER):
    """Calcula la influencia limitada de Huber."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    absoluto = np.abs(r)
    return np.where(absoluto <= delta, r, delta * np.sign(r))
```

#### Peso IRLS de Huber

Calcula el peso IRLS de Huber.

```python
def calcular_peso_huber(r, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    absoluto = np.abs(r)
    peso = np.ones_like(absoluto, dtype=float)
    mascara = absoluto > delta
    peso[mascara] = delta / absoluto[mascara]
    return peso
```

#### Pérdida de Cauchy

Calcula la pérdida de Cauchy.

```python
def calcular_perdida_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return 0.5 * escala**2 * np.log1p((r / escala) ** 2)
```

#### Influencia de Cauchy

Calcula la influencia de Cauchy.

```python
def calcular_influencia_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula la influencia de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return r / (1.0 + (r / escala) ** 2)
```

#### Peso de Cauchy

Calcula el peso de Cauchy.

```python
def calcular_peso_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return 1.0 / (1.0 + (r / escala) ** 2)
```

#### Pérdida de Tukey

Calcula la pérdida biweight de Tukey.

```python
def calcular_perdida_tukey(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida biweight de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.full_like(r, escala**2 / 6.0, dtype=float)
    resultado[dentro] = (escala**2 / 6.0) * (
        1.0 - (1.0 - u[dentro] ** 2) ** 3
    )
    return resultado
```

#### Influencia de Tukey

Calcula la influencia redescendente de Tukey.

```python
def calcular_influencia_tukey(r, escala=ESCALA_KERNEL):
    """Calcula la influencia redescendente de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.zeros_like(r, dtype=float)
    resultado[dentro] = r[dentro] * (1.0 - u[dentro] ** 2) ** 2
    return resultado
```

#### Peso de Tukey

Calcula el peso de Tukey.

```python
def calcular_peso_tukey(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.zeros_like(r, dtype=float)
    resultado[dentro] = (1.0 - u[dentro] ** 2) ** 2
    return resultado
```

#### Pérdida de Geman-McClure

Calcula la pérdida de Geman-McClure.

```python
def calcular_perdida_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return 0.5 * r**2 / (1.0 + u2)
```

#### Influencia de Geman-McClure

Calcula la influencia de Geman-McClure.

```python
def calcular_influencia_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula la influencia de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return r / (1.0 + u2) ** 2
```

#### Peso de Geman-McClure

Calcula el peso de Geman-McClure.

```python
def calcular_peso_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return 1.0 / (1.0 + u2) ** 2
```

#### Curvas comparativas de los kernels

Evalúa pérdida, influencia y peso para cinco kernels.

```python
def crear_curvas_kernels(maximo=18.0, numero=361):
    """Evalúa pérdida, influencia y peso para cinco kernels."""

    r = np.linspace(0.0, float(maximo), int(numero), dtype=float)
    curvas = {
        "least_squares": {
            "loss": calcular_perdida_cuadratica(r),
            "influence": calcular_influencia_cuadratica(r),
            "weight": calcular_peso_cuadratico(r),
        },
        "huber": {
            "loss": calcular_perdida_huber(r),
            "influence": calcular_influencia_huber(r),
            "weight": calcular_peso_huber(r),
        },
        "cauchy": {
            "loss": calcular_perdida_cauchy(r),
            "influence": calcular_influencia_cauchy(r),
            "weight": calcular_peso_cauchy(r),
        },
        "tukey": {
            "loss": calcular_perdida_tukey(r),
            "influence": calcular_influencia_tukey(r),
            "weight": calcular_peso_tukey(r),
        },
        "geman_mcclure": {
            "loss": calcular_perdida_geman_mcclure(r),
            "influence": calcular_influencia_geman_mcclure(r),
            "weight": calcular_peso_geman_mcclure(r),
        },
    }
    return {
        "r": r,
        "curves": curvas,
        "delta_huber": DELTA_HUBER,
        "scale": ESCALA_KERNEL,
    }
```

### 6.7.45.5. Residuos, jacobianos y sistema global


El sistema global se construye mediante:

```math
H
=
J^T\Omega_{\mathrm{ef}}J
```

```math
g
=
J^T\Omega_{\mathrm{ef}}e
```

En modo robusto:

```math
\Omega_{i,\mathrm{ef}}
=
w_i\Omega_i
```

#### Residuo del prior

Calcula el error geométrico de un prior.

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el error geométrico de un prior."""

    return calcular_movimiento_relativo(medicion, pose)
```

#### Predicción pose-pose

Predice la medición relativa entre dos poses.

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Predice la medición relativa entre dos poses."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

#### Residuo de una restricción relativa

Calcula z⁻¹ ⊕ (xᵢ⁻¹ ⊕ xⱼ).

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z⁻¹ ⊕ (xᵢ⁻¹ ⊕ xⱼ)."""

    prediccion = calcular_prediccion_relativa(pose_origen, pose_destino)
    return calcular_movimiento_relativo(medicion, prediccion)
```

#### Residuo de cualquier factor

Calcula el residuo de un prior, odometría o cierre.

```python
def calcular_residuo_factor(graph, factor_name, poses):
    """Calcula el residuo de un prior, odometría o cierre."""

    poses = validar_trayectoria(poses, "poses")
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    factor = obtener_factor(graph, factor_name)

    if factor["factor_type"] == "prior":
        nombre = factor["variables"][0]
        return calcular_residuo_prior(
            poses[indices[nombre]],
            factor["measurement"],
        )

    origen, destino = factor["variables"]
    return calcular_residuo_relativo(
        poses[indices[origen]],
        poses[indices[destino]],
        factor["measurement"],
    )
```

#### Jacobianos locales numéricos

Calcula bloques jacobianos mediante diferencias centrales.

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    poses,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula bloques jacobianos mediante diferencias centrales."""

    poses = validar_trayectoria(poses, "poses")
    epsilon = float(epsilon)
    if epsilon <= 0.0 or not np.isfinite(epsilon):
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    bloques = {}

    for nombre in factor["variables"]:
        indice_pose = indices[nombre]
        bloque = np.zeros((3, 3), dtype=float)

        for componente in range(3):
            delta = np.zeros(3, dtype=float)
            delta[componente] = epsilon

            poses_mas = poses.copy()
            poses_menos = poses.copy()
            poses_mas[indice_pose] = aplicar_incremento_local(
                poses[indice_pose],
                delta,
            )
            poses_menos[indice_pose] = aplicar_incremento_local(
                poses[indice_pose],
                -delta,
            )

            residuo_mas = calcular_residuo_factor(
                graph,
                factor_name,
                poses_mas,
            )
            residuo_menos = calcular_residuo_factor(
                graph,
                factor_name,
                poses_menos,
            )
            diferencia = residuo_mas - residuo_menos
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

#### Peso efectivo de un factor

Calcula el peso efectivo de un factor para el modo solicitado.

```python
def calcular_peso_factor(factor, residuo, modo):
    """Calcula el peso efectivo de un factor para el modo solicitado."""

    if modo == "quadratic":
        return 1.0
    if modo != "huber":
        raise ValueError(f"Modo de optimización desconocido: {modo!r}")

    kernel = factor.get("robust_kernel")
    if not kernel or kernel.get("type") != "huber":
        return 1.0

    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    return float(calcular_peso_huber(np.array([norma]), kernel["delta"])[0])
```

#### Coste de un factor

Calcula el coste cuadrático o robusto de un factor.

```python
def calcular_coste_factor(factor, residuo, modo):
    """Calcula el coste cuadrático o robusto de un factor."""

    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    if modo == "quadratic":
        return float(calcular_perdida_cuadratica(np.array([norma]))[0])
    if modo == "huber":
        kernel = factor.get("robust_kernel")
        if kernel and kernel.get("type") == "huber":
            return float(
                calcular_perdida_huber(
                    np.array([norma]),
                    kernel["delta"],
                )[0]
            )
        return float(calcular_perdida_cuadratica(np.array([norma]))[0])
    raise ValueError(f"Modo de optimización desconocido: {modo!r}")
```

#### Ensamblaje de residuo, Jacobiano, Hessiana y gradiente

Ensambla residuo, J, Ω efectiva, Hessiana, gradiente y costes.

```python
def ensamblar_sistema(
    graph,
    poses,
    modo="quadratic",
    incluir_prior=True,
):
    """Ensambla residuo, J, Ω efectiva, Hessiana, gradiente y costes."""

    poses = validar_trayectoria(poses, "poses")
    factores = list(graph.graph["factor_order"])
    if incluir_prior:
        factores = ["prior_x0"] + factores

    numero_filas = 3 * len(factores)
    numero_columnas = 3 * len(graph.graph["variable_order"])
    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion_efectiva = np.zeros((numero_filas, numero_filas), dtype=float)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }

    factor_slices = {}
    weights = {}
    mahalanobis = {}
    factor_costs = {}
    cost_by_type = {
        "prior": 0.0,
        "odometry": 0.0,
        "loop_correct": 0.0,
        "loop_false": 0.0,
    }

    for indice_factor, factor_name in enumerate(factores):
        filas = slice(3 * indice_factor, 3 * indice_factor + 3)
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, poses)
        residual[filas] = residuo

        peso = calcular_peso_factor(factor, residuo, modo)
        coste = calcular_coste_factor(factor, residuo, modo)
        norma = calcular_norma_mahalanobis(residuo, factor["information"])

        informacion_efectiva[filas, filas] = peso * factor["information"]
        weights[factor_name] = peso
        mahalanobis[factor_name] = norma
        factor_costs[factor_name] = coste
        cost_by_type[factor["factor_type"]] += coste

        bloques = calcular_jacobianos_locales_numericos(
            graph,
            factor_name,
            poses,
        )
        for variable, bloque in bloques.items():
            columna = 3 * indices[variable]
            jacobiano[filas, columna : columna + 3] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion_efectiva @ jacobiano
    gradiente = jacobiano.T @ informacion_efectiva @ residual
    coste_total = float(sum(factor_costs.values()))

    return {
        "mode": modo,
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion_efectiva,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste_total,
        "cost_by_type": cost_by_type,
        "factor_costs": factor_costs,
        "weights": weights,
        "mahalanobis": mahalanobis,
    }
```

#### Actualización del estado completo

Aplica un vector de incrementos locales a todas las poses.

```python
def aplicar_incremento_estado(poses, incremento):
    """Aplica un vector de incrementos locales a todas las poses."""

    poses = validar_trayectoria(poses, "poses")
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3 * len(poses),):
        raise ValueError("La dimensión del incremento no coincide con el estado.")
    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe ser finito.")

    resultado = []
    for indice, pose in enumerate(poses):
        delta = incremento[3 * indice : 3 * indice + 3]
        resultado.append(aplicar_incremento_local(pose, delta))
    return validar_trayectoria(np.asarray(resultado), "poses actualizadas")
```

### 6.7.45.6. Métricas, análisis y optimización


La optimización utiliza Levenberg-Marquardt.

Cada paso candidato se acepta únicamente si disminuye el objetivo correspondiente al modo seleccionado.

#### Métricas de trayectoria

Calcula errores de posición y orientación respecto a la referencia.

```python
def calcular_metricas_trayectoria(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación respecto a la referencia."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2],
        axis=1,
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2],
                trayectoria[:, 2],
            )
        ],
        dtype=float,
    )

    return {
        "position_errors": errores_posicion,
        "orientation_errors": errores_angulo,
        "position_rmse": float(np.sqrt(np.mean(errores_posicion**2))),
        "position_mae": float(np.mean(errores_posicion)),
        "position_max": float(np.max(errores_posicion)),
        "orientation_rmse_deg": float(
            np.rad2deg(np.sqrt(np.mean(errores_angulo**2)))
        ),
        "orientation_max_deg": float(
            np.rad2deg(np.max(np.abs(errores_angulo)))
        ),
    }
```

#### Análisis individual de un factor

Resume residuo, Mahalanobis, peso y coste de un factor.

```python
def analizar_factor(graph, poses, factor_name, modo):
    """Resume residuo, Mahalanobis, peso y coste de un factor."""

    factor = obtener_factor(graph, factor_name)
    residuo = calcular_residuo_factor(graph, factor_name, poses)
    return {
        "residual": residuo,
        "translation": float(np.linalg.norm(residuo[:2])),
        "orientation_deg": float(np.rad2deg(abs(residuo[2]))),
        "mahalanobis": calcular_norma_mahalanobis(
            residuo,
            factor["information"],
        ),
        "weight": calcular_peso_factor(factor, residuo, modo),
        "cost": calcular_coste_factor(factor, residuo, modo),
    }
```

#### Resolución del incremento de Levenberg-Marquardt

Resuelve el sistema amortiguado de Levenberg-Marquardt.

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)

    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene dimensión incorrecta.")
    if damping <= 0.0 or not np.isfinite(damping):
        raise ValueError("El damping debe ser positivo y finito.")

    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)

    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]

    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento calculado no es finito.")
    return incremento
```

#### Optimización del pose graph

Optimiza el mismo grafo con coste cuadrático o Huber mediante IRLS.

```python
def optimizar_pose_graph(
    graph,
    poses_iniciales,
    trayectoria_real,
    modo="quadratic",
    max_iteraciones=MAX_ITERACIONES,
):
    """Optimiza el mismo grafo con coste cuadrático o Huber mediante IRLS."""

    poses = validar_trayectoria(poses_iniciales, "poses iniciales")
    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    damping = LAMBDA_INICIAL
    history = []
    converged = False
    false_name = graph.graph.get("false_loop_factor_name")
    correct_name = graph.graph.get("correct_loop_factor_name")

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, poses, modo=modo)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(14):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(poses, incremento)
            sistema_candidato = ensamblar_sistema(
                graph,
                candidato,
                modo=modo,
            )

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "poses_before": poses.copy(),
                "poses_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": sistema_candidato["cost"],
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": sistema_candidato["cost"] < coste_antes,
                "weights_before": dict(sistema["weights"]),
                "mahalanobis_before": dict(sistema["mahalanobis"]),
            }

            if sistema_candidato["cost"] < coste_antes:
                poses = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, poses, modo=modo)
        metricas = calcular_metricas_trayectoria(trayectoria_real, poses)
        pesos_correctos = [
            peso
            for nombre, peso in sistema_despues["weights"].items()
            if nombre != false_name
        ]
        reducidos = sum(
            peso < 0.999999
            for peso in sistema_despues["weights"].values()
        )

        mejor_intento.update(
            {
                "poses_after": poses.copy(),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "rmse_after": metricas["position_rmse"],
                "angle_rmse_after_deg": metricas["orientation_rmse_deg"],
                "weights_after": dict(sistema_despues["weights"]),
                "mahalanobis_after": dict(sistema_despues["mahalanobis"]),
                "false_weight_after": (
                    sistema_despues["weights"].get(false_name)
                    if false_name is not None
                    else None
                ),
                "false_mahalanobis_after": (
                    sistema_despues["mahalanobis"].get(false_name)
                    if false_name is not None
                    else None
                ),
                "correct_loop_weight_after": sistema_despues["weights"].get(
                    correct_name,
                    1.0,
                ),
                "minimum_weight_after": float(
                    min(sistema_despues["weights"].values())
                ),
                "mean_inlier_weight_after": float(np.mean(pesos_correctos)),
                "reduced_factor_count_after": int(reducidos),
            }
        )
        history.append(mejor_intento)

        if not aceptado:
            break

        mejora_relativa = (
            coste_antes - sistema_despues["cost"]
        ) / max(coste_antes, 1.0)

        if mejor_intento["step_norm"] < TOLERANCIA_INCREMENTO:
            converged = True
            break
        if mejora_relativa < TOLERANCIA_COSTE_RELATIVO:
            converged = True
            break

    return {
        "mode": modo,
        "initial_poses": validar_trayectoria(poses_iniciales),
        "optimized_poses": poses,
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, poses, modo=modo),
    }
```

#### Construcción del resultado completo

Compara referencia limpia, mínimos cuadrados y Huber.

```python
def crear_resultado_funciones_robustas():
    """Compara referencia limpia, mínimos cuadrados y Huber."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )

    graph_clean = crear_pose_graph_robusto(
        trayectoria_real,
        odometria["measured"],
        trayectoria_inicial,
        incluir_factor_falso=False,
    )
    graph_full = crear_pose_graph_robusto(
        trayectoria_real,
        odometria["measured"],
        trayectoria_inicial,
        incluir_factor_falso=True,
    )

    optimizacion_limpia = optimizar_pose_graph(
        graph_clean,
        trayectoria_inicial,
        trayectoria_real,
        modo="quadratic",
    )
    optimizacion_cuadratica = optimizar_pose_graph(
        graph_full,
        trayectoria_inicial,
        trayectoria_real,
        modo="quadratic",
    )
    optimizacion_robusta = optimizar_pose_graph(
        graph_full,
        trayectoria_inicial,
        trayectoria_real,
        modo="huber",
    )

    trayectoria_limpia = optimizacion_limpia["optimized_poses"]
    trayectoria_cuadratica = optimizacion_cuadratica["optimized_poses"]
    trayectoria_robusta = optimizacion_robusta["optimized_poses"]

    false_name = graph_full.graph["false_loop_factor_name"]
    correct_name = graph_full.graph["correct_loop_factor_name"]

    resultado = {
        "true_trajectory": trayectoria_real,
        "initial_trajectory": trayectoria_inicial,
        "clean_trajectory": trayectoria_limpia,
        "quadratic_trajectory": trayectoria_cuadratica,
        "robust_trajectory": trayectoria_robusta,
        "odometry": odometria,
        "graph_clean": graph_clean,
        "graph": graph_full,
        "correct_loop_factor_name": correct_name,
        "false_loop_factor_name": false_name,
        "clean_optimization": optimizacion_limpia,
        "quadratic_optimization": optimizacion_cuadratica,
        "robust_optimization": optimizacion_robusta,
        "initial_quadratic_system": ensamblar_sistema(
            graph_full,
            trayectoria_inicial,
            modo="quadratic",
        ),
        "initial_robust_system": ensamblar_sistema(
            graph_full,
            trayectoria_inicial,
            modo="huber",
        ),
        "final_quadratic_system": optimizacion_cuadratica["final_system"],
        "final_robust_system": optimizacion_robusta["final_system"],
        "initial_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_inicial,
        ),
        "clean_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_limpia,
        ),
        "quadratic_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_cuadratica,
        ),
        "robust_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_robusta,
        ),
        "false_factor": {
            "initial_quadratic": analizar_factor(
                graph_full,
                trayectoria_inicial,
                false_name,
                "quadratic",
            ),
            "initial_robust": analizar_factor(
                graph_full,
                trayectoria_inicial,
                false_name,
                "huber",
            ),
            "final_quadratic": analizar_factor(
                graph_full,
                trayectoria_cuadratica,
                false_name,
                "quadratic",
            ),
            "final_robust": analizar_factor(
                graph_full,
                trayectoria_robusta,
                false_name,
                "huber",
            ),
        },
        "correct_factor": {
            "final_quadratic": analizar_factor(
                graph_full,
                trayectoria_cuadratica,
                correct_name,
                "quadratic",
            ),
            "final_robust": analizar_factor(
                graph_full,
                trayectoria_robusta,
                correct_name,
                "huber",
            ),
        },
        "kernel_curves": crear_curvas_kernels(),
        "parameters": {
            "delta_huber": DELTA_HUBER,
            "kernel_scale": ESCALA_KERNEL,
            "false_origin": INDICE_FALSO_ORIGEN,
            "false_target": INDICE_FALSO_DESTINO,
        },
    }
    return resultado
```

### 6.7.45.7. Validaciones finales


Las comprobaciones verifican continuidad de Huber, estructura del grafo, dimensiones del sistema, simetría de la Hessiana, convergencia y ventaja de la solución robusta.

#### Validación de los kernels

Comprueba continuidad, positividad y comportamiento de los kernels.

```python
def validar_kernels(resultado):
    """Comprueba continuidad, positividad y comportamiento de los kernels."""

    curvas = resultado["kernel_curves"]
    r = curvas["r"]
    if r.ndim != 1 or len(r) < 100:
        raise AssertionError("El dominio de las curvas es insuficiente.")

    for nombre, datos in curvas["curves"].items():
        for clave in ("loss", "influence", "weight"):
            valores = np.asarray(datos[clave], dtype=float)
            if valores.shape != r.shape or not np.all(np.isfinite(valores)):
                raise AssertionError(f"Curva inválida: {nombre}/{clave}.")
        if np.any(datos["loss"] < -1e-12):
            raise AssertionError("Las pérdidas no pueden ser negativas.")
        if np.any(datos["weight"] < -1e-12):
            raise AssertionError("Los pesos no pueden ser negativos.")

    delta = DELTA_HUBER
    epsilon = 1e-8
    izquierda = float(calcular_perdida_huber(np.array([delta - epsilon]))[0])
    derecha = float(calcular_perdida_huber(np.array([delta + epsilon]))[0])
    if abs(izquierda - derecha) > 1e-6:
        raise AssertionError("La pérdida de Huber no es continua.")

    influencia_izquierda = float(
        calcular_influencia_huber(np.array([delta - epsilon]))[0]
    )
    influencia_derecha = float(
        calcular_influencia_huber(np.array([delta + epsilon]))[0]
    )
    if abs(influencia_izquierda - influencia_derecha) > 1e-6:
        raise AssertionError("La influencia de Huber no es continua.")

    if not np.isclose(
        calcular_peso_huber(np.array([0.5 * delta]))[0],
        1.0,
        atol=1e-12,
    ):
        raise AssertionError("Huber debe conservar peso uno bajo el umbral.")
    if not calcular_peso_huber(np.array([4.0 * delta]))[0] < 1.0:
        raise AssertionError("Huber debe reducir pesos sobre el umbral.")
```

#### Validación del pose graph

Comprueba nodos, factores, conectividad y falso cierre.

```python
def validar_grafo(resultado):
    """Comprueba nodos, factores, conectividad y falso cierre."""

    graph = resultado["graph"]
    if graph.number_of_nodes() != NUMERO_POSES:
        raise AssertionError("Número de poses incorrecto.")
    if not nx.is_connected(graph):
        raise AssertionError("El pose graph debe ser conexo.")
    if graph.graph["false_loop_factor_name"] is None:
        raise AssertionError("Debe existir una arista falsa.")
    false_factor = obtener_factor(graph, graph.graph["false_loop_factor_name"])
    if not false_factor.get("is_false", False):
        raise AssertionError("La arista falsa debe estar identificada.")
    if "prior" not in graph.graph:
        raise AssertionError("El grafo debe contener un prior.")
```

#### Validación de los sistemas lineales

Comprueba dimensiones, simetría y construcción de H y g.

```python
def validar_sistemas(resultado):
    """Comprueba dimensiones, simetría y construcción de H y g."""

    dimension = 3 * NUMERO_POSES
    for clave in (
        "initial_quadratic_system",
        "initial_robust_system",
        "final_quadratic_system",
        "final_robust_system",
    ):
        sistema = resultado[clave]
        h = sistema["hessian"]
        j = sistema["jacobian"]
        omega = sistema["information"]
        e = sistema["residual"]
        if h.shape != (dimension, dimension):
            raise AssertionError("Dimensión de Hessiana incorrecta.")
        if j.shape[1] != dimension:
            raise AssertionError("Dimensión de Jacobiano incorrecta.")
        if not np.allclose(h, h.T, atol=1e-8):
            raise AssertionError("La Hessiana debe ser simétrica.")
        if not np.allclose(h, j.T @ omega @ j, atol=1e-7):
            raise AssertionError("Debe cumplirse H=JᵀΩJ.")
        if not np.allclose(
            sistema["gradient"],
            j.T @ omega @ e,
            atol=1e-7,
        ):
            raise AssertionError("Debe cumplirse g=JᵀΩe.")
        if sistema["cost"] < 0.0 or not np.isfinite(sistema["cost"]):
            raise AssertionError("El coste debe ser no negativo y finito.")
```

#### Validación de las optimizaciones

Comprueba convergencia y ventaja de la solución robusta.

```python
def validar_optimizaciones(resultado):
    """Comprueba convergencia y ventaja de la solución robusta."""

    quadratic = resultado["quadratic_optimization"]
    robust = resultado["robust_optimization"]
    clean = resultado["clean_optimization"]

    for optimizacion in (clean, quadratic, robust):
        if not optimizacion["history"]:
            raise AssertionError("Cada optimización debe producir historial.")
        costes = [entrada["cost_after"] for entrada in optimizacion["history"]]
        if any(
            siguiente > anterior + 1e-9
            for anterior, siguiente in zip(costes[:-1], costes[1:])
        ):
            raise AssertionError("Los costes aceptados no deben aumentar.")

    rmse_q = resultado["quadratic_metrics"]["position_rmse"]
    rmse_r = resultado["robust_metrics"]["position_rmse"]
    rmse_clean = resultado["clean_metrics"]["position_rmse"]
    if not rmse_r < rmse_q:
        raise AssertionError("La solución robusta debe mejorar el RMSE.")
    if not abs(rmse_r - rmse_clean) < abs(rmse_q - rmse_clean):
        raise AssertionError("La solución robusta debe acercarse a la referencia limpia.")

    peso_falso = resultado["false_factor"]["final_robust"]["weight"]
    peso_correcto = resultado["correct_factor"]["final_robust"]["weight"]
    if not 0.0 < peso_falso < 0.5:
        raise AssertionError("El falso factor debe quedar fuertemente atenuado.")
    if not peso_correcto > 0.9:
        raise AssertionError("El cierre correcto debe conservar peso alto.")
```

#### Validación y resumen final

Ejecuta todas las comprobaciones y devuelve un resumen.

```python
def validar_resultados(resultado, estados):
    """Ejecuta todas las comprobaciones y devuelve un resumen."""

    validar_kernels(resultado)
    validar_grafo(resultado)
    validar_sistemas(resultado)
    validar_optimizaciones(resultado)

    if len(estados) < 70:
        raise AssertionError("Se requieren suficientes estados didácticos.")

    false_initial = resultado["false_factor"]["initial_robust"]
    false_final = resultado["false_factor"]["final_robust"]

    return {
        "pose_count": NUMERO_POSES,
        "odometry_count": NUMERO_POSES - 1,
        "factor_count": 1 + len(resultado["graph"].graph["factor_order"]),
        "state_dimension": 3 * NUMERO_POSES,
        "state_count": len(estados),
        "clean_iterations": resultado["clean_optimization"]["iterations"],
        "quadratic_iterations": resultado["quadratic_optimization"]["iterations"],
        "robust_iterations": resultado["robust_optimization"]["iterations"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "clean_rmse": resultado["clean_metrics"]["position_rmse"],
        "quadratic_rmse": resultado["quadratic_metrics"]["position_rmse"],
        "robust_rmse": resultado["robust_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "quadratic_angle_rmse_deg": resultado["quadratic_metrics"]["orientation_rmse_deg"],
        "robust_angle_rmse_deg": resultado["robust_metrics"]["orientation_rmse_deg"],
        "initial_false_mahalanobis": false_initial["mahalanobis"],
        "final_false_mahalanobis": false_final["mahalanobis"],
        "initial_false_weight": false_initial["weight"],
        "final_false_weight": false_final["weight"],
        "final_correct_weight": resultado["correct_factor"]["final_robust"]["weight"],
        "initial_quadratic_cost": resultado["initial_quadratic_system"]["cost"],
        "final_quadratic_cost": resultado["final_quadratic_system"]["cost"],
        "initial_robust_cost": resultado["initial_robust_system"]["cost"],
        "final_robust_cost": resultado["final_robust_system"]["cost"],
        "jacobian_shape": resultado["final_robust_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_robust_system"]["hessian"].shape,
        "quadratic_converged": resultado["quadratic_optimization"]["converged"],
        "robust_converged": resultado["robust_optimization"]["converged"],
    }
```

---

### Resultados calculados

#### Estructura del pose graph

| Magnitud | Resultado |
|---|---:|
| Poses | `16` |
| Aristas del grafo | `17` |
| Factores totales | `18` |
| Factores de odometría | `15` |
| Dimensión del estado | `48` |
| Filas del residuo | `54` |
| Forma del Jacobiano | `(54, 48)` |
| Forma de la Hessiana | `(48, 48)` |

#### Factores del grafo

| Factor | Tipo | Variables | Medición | Kernel | Falso |
|---|---|---|---|---|:---:|
| `prior_x0` | `prior` | `x0` | `(0.000000, 0.000000, 90.000000°)` | ninguno | `no` |
| `odom_0_1` | `odometry` | `x0, x1` | `(1.107456, 0.496871, 41.969332°)` | ninguno | `no` |
| `odom_1_2` | `odometry` | `x1, x2` | `(1.641430, 0.341396, 19.837860°)` | ninguno | `no` |
| `odom_2_3` | `odometry` | `x2, x3` | `(1.998938, 0.220521, 11.792831°)` | ninguno | `no` |
| `odom_3_4` | `odometry` | `x3, x4` | `(1.984569, 0.203735, 12.491452°)` | ninguno | `no` |
| `odom_4_5` | `odometry` | `x4, x5` | `(1.683307, 0.256162, 19.628910°)` | ninguno | `no` |
| `odom_5_6` | `odometry` | `x5, x6` | `(1.362026, 0.332113, 29.061266°)` | ninguno | `no` |
| `odom_6_7` | `odometry` | `x6, x7` | `(1.301781, 0.338025, 27.446612°)` | ninguno | `no` |
| `odom_7_8` | `odometry` | `x7, x8` | `(1.405659, 0.265374, 20.158886°)` | ninguno | `no` |
| `odom_8_9` | `odometry` | `x8, x9` | `(1.407663, 0.245076, 20.166321°)` | ninguno | `no` |
| `odom_9_10` | `odometry` | `x9, x10` | `(1.304799, 0.309230, 27.466566°)` | ninguno | `no` |
| `odom_10_11` | `odometry` | `x10, x11` | `(1.343508, 0.378456, 29.087430°)` | ninguno | `no` |
| `odom_11_12` | `odometry` | `x11, x12` | `(1.660821, 0.328140, 19.653011°)` | ninguno | `no` |
| `odom_12_13` | `odometry` | `x12, x13` | `(1.970069, 0.231376, 12.505869°)` | ninguno | `no` |
| `odom_13_14` | `odometry` | `x13, x14` | `(1.992164, 0.192636, 11.793005°)` | ninguno | `no` |
| `odom_14_15` | `odometry` | `x14, x15` | `(1.653008, 0.237067, 19.823737°)` | ninguno | `no` |
| `loop_15_0_correcto` | `loop_correct` | `x15, x0` | `(1.145490, 0.364293, 41.815369°)` | huber($\delta=1.0$) | `no` |
| `loop_3_11_falso` | `loop_false` | `x3, x11` | `(0.180000, -0.120000, 1.500000°)` | huber($\delta=1.0$) | `sí` |

El prior y la odometría no utilizan kernel robusto.

Los dos cierres almacenan la configuración de Huber, aunque el modo cuadrático ignora ese kernel y fija todos los pesos en uno.

#### Covarianzas

| Factor | $\sigma_x$ | $\sigma_y$ | $\sigma_\theta$ |
|---|---:|---:|---:|
| Prior | `0.015000 m` | `0.015000 m` | `0.300000°` |
| Odometría | `0.085000 m` | `0.075000 m` | `1.800000°` |
| Cierre correcto | `0.045000 m` | `0.045000 m` | `0.750000°` |
| Cierre falso | `0.040000 m` | `0.040000 m` | `0.650000°` |

#### Comparación de las cuatro trayectorias

| Trayectoria | RMSE posición | MAE posición | Error máximo | RMSE angular | Error angular máximo |
|---|---:|---:|---:|---:|---:|
| Inicial por odometría | `0.186802465 m` | `0.163236767 m` | `0.381886891 m` | `2.611627639°` | `4.518456053°` |
| Referencia limpia | `0.098189293 m` | `0.086181515 m` | `0.144141123 m` | `0.163340137°` | `0.269944704°` |
| Cuadrática con falso factor | `3.343673314 m` | `3.008827789 m` | `5.403127249 m` | `47.639010772°` | `104.300851427°` |
| Huber con falso factor | `0.141491220 m` | `0.128394206 m` | `0.211541166 m` | `1.850300181°` | `4.165013315°` |

La solución cuadrática desplaza y gira gran parte de la trayectoria para reducir el residuo de una única arista falsa.

La solución robusta permanece mucho más próxima a la referencia sin outlier.

#### Costes iniciales y finales

| Sistema | Coste inicial | Coste final | Iteraciones | Convergencia |
|---|---:|---:|---:|:---:|
| Referencia limpia | `64.819073438298` | `0.227295825677` | `5` | `sí` |
| Mínimos cuadrados | `52259.064346393337` | `2760.084637277431` | `30` | `sí` |
| Huber | `333.477952388201` | `319.406539591819` | `9` | `sí` |

Los costes cuadrático y robusto no deben compararse entre sí como si fueran la misma función.

Cada columna representa un objetivo distinto.

#### Coste por tipo de factor

| Sistema | Prior | Odometría | Cierre correcto | Cierre falso |
|---|---:|---:|---:|---:|
| Cuadrático inicial | `0.000000000000` | `0.000000000000` | `64.819073438298` | `52194.245272955042` |
| Cuadrático final | `0.000000000000` | `2601.815000441399` | `54.168948297423` | `104.100688538609` |
| Huber inicial | `0.000000000000` | `0.000000000000` | `10.885874884109` | `322.592077504092` |
| Huber final | `0.000000000000` | `7.829937815250` | `0.165535369555` | `311.411066407014` |

En la solución cuadrática final, el algoritmo reduce el coste del falso cierre a costa de aumentar mucho los residuos de odometría.

En la solución robusta, la odometría y el cierre correcto permanecen coherentes, mientras el falso factor conserva un residuo grande pero recibe un peso muy pequeño.

#### Análisis del cierre falso

| Estado | Modo | Error traslacional | Error angular | Mahalanobis | Peso | Coste |
|---|---|---:|---:|---:|---:|---:|
| Inicial | Cuadrático | `7.051662501 m` | `175.992557116°` | `323.092077504` | `1.000000000000` | `52194.245272955` |
| Inicial | Huber | `7.051662501 m` | `175.992557116°` | `323.092077504` | `0.003095092915` | `322.592077504` |
| Final | Cuadrático | `0.345145252 m` | `7.517218351°` | `14.429184907` | `1.000000000000` | `104.100688539` |
| Final | Huber | `6.738727321 m` | `170.625909572°` | `311.911066407` | `0.003206042067` | `311.411066407` |

En mínimos cuadrados:

```math
w_{\mathrm{falso}}=1
```

En Huber:

```math
w_{\mathrm{falso}}
\approx
0.003206
```

El factor sigue existiendo, pero su información efectiva queda fuertemente reducida.

#### Comparación del cierre correcto

| Modo final | Error traslacional | Error angular | Mahalanobis | Peso | Coste |
|---|---:|---:|---:|---:|---:|
| Cuadrático | `0.466469840 m` | `0.705165290°` | `10.408549207` | `1.000000000000` | `54.168948297` |
| Huber | `0.025857805 m` | `0.022312042°` | `0.575387469` | `1.000000000000` | `0.165535370` |

El cierre correcto conserva peso unitario en la solución robusta:

```math
w_{\mathrm{correcto}}=1
```

#### Pesos finales de todos los factores

| Factor | Tipo | Mahalanobis cuadrático | Peso cuadrático | Mahalanobis robusto | Peso robusto |
|---|---|---:|---:|---:|---:|
| `prior_x0` | `prior` | `0.000000004` | `1.000000000` | `0.000000004` | `1.000000000000` |
| `odom_0_1` | `odometry` | `19.118258670` | `1.000000000` | `1.021855902` | `1.000000000000` |
| `odom_1_2` | `odometry` | `21.901337929` | `1.000000000` | `1.328911925` | `1.000000000000` |
| `odom_2_3` | `odometry` | `27.389425799` | `1.000000000` | `1.973259189` | `1.000000000000` |
| `odom_3_4` | `odometry` | `12.739640216` | `1.000000000` | `0.574253646` | `1.000000000000` |
| `odom_4_5` | `odometry` | `12.383813858` | `1.000000000` | `0.567710810` | `1.000000000000` |
| `odom_5_6` | `odometry` | `11.677903792` | `1.000000000` | `0.525255467` | `1.000000000000` |
| `odom_6_7` | `odometry` | `11.075333363` | `1.000000000` | `0.454808805` | `1.000000000000` |
| `odom_7_8` | `odometry` | `10.883829705` | `1.000000000` | `0.372739151` | `1.000000000000` |
| `odom_8_9` | `odometry` | `11.180605457` | `1.000000000` | `0.298314924` | `1.000000000000` |
| `odom_9_10` | `odometry` | `11.817674575` | `1.000000000` | `0.250402974` | `1.000000000000` |
| `odom_10_11` | `odometry` | `12.467301414` | `1.000000000` | `0.231871845` | `1.000000000000` |
| `odom_11_12` | `odometry` | `28.901463118` | `1.000000000` | `1.831798270` | `1.000000000000` |
| `odom_12_13` | `odometry` | `27.398160832` | `1.000000000` | `1.344412576` | `1.000000000000` |
| `odom_13_14` | `odometry` | `22.722840827` | `1.000000000` | `1.079872745` | `1.000000000000` |
| `odom_14_15` | `odometry` | `19.817749775` | `1.000000000` | `1.071294801` | `1.000000000000` |
| `loop_15_0_correcto` | `loop_correct` | `10.408549207` | `1.000000000` | `0.575387469` | `1.000000000000` |
| `loop_3_11_falso` | `loop_false` | `14.429184907` | `1.000000000` | `311.911066407` | `0.003206042067` |

Solo el cierre falso queda claramente atenuado en el sistema robusto.

Los factores coherentes conservan peso uno.

#### Historial de la optimización limpia

| Iteración | Coste | RMSE posición | RMSE angular | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|
| `1` | `5.095607625893e-01` | `0.097378010 m` | `0.305841301°` | `3.200000000000e-04` | `7.138232545035e-01` |
| `2` | `2.273403866820e-01` | `0.098397804 m` | `0.166212041°` | `1.024000000000e-04` | `1.208756850691e-01` |
| `3` | `2.272958492528e-01` | `0.098196897 m` | `0.163396061°` | `3.276800000000e-05` | `7.457377502945e-03` |
| `4` | `2.272958256779e-01` | `0.098189357 m` | `0.163340589°` | `1.048576000000e-05` | `1.780934223414e-04` |
| `5` | `2.272958256766e-01` | `0.098189293 m` | `0.163340137°` | `3.355443200000e-06` | `1.356465391130e-06` |

#### Historial de mínimos cuadrados con el falso factor

| Iteración | Coste | RMSE posición | RMSE angular | Mahalanobis falso | Peso falso | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `1` | `1.170428187909e+04` | `2.931838581 m` | `45.572115651°` | `119.909667702` | `1.000000000` | `3.200000000000e-04` | `1.194894872166e+01` |
| `2` | `3.078305671991e+03` | `2.883191799 m` | `55.325644936°` | `24.426521276` | `1.000000000` | `1.024000000000e-04` | `9.984742245906e+00` |
| `3` | `2.835614488987e+03` | `2.916031820 m` | `48.632435058°` | `15.354578985` | `1.000000000` | `3.276800000000e-05` | `5.632146769165e+00` |
| `4` | `2.785216598689e+03` | `2.991940942 m` | `49.720820034°` | `14.837894765` | `1.000000000` | `1.048576000000e-05` | `8.788189245949e-01` |
| `5` | `2.770258910606e+03` | `3.182074063 m` | `47.822582037°` | `14.764109243` | `1.000000000` | `3.355443200000e-06` | `1.717825139786e+00` |
| `6` | `2.764278666748e+03` | `3.182797689 m` | `48.455010594°` | `14.541744907` | `1.000000000` | `1.073741824000e-06` | `2.524992679075e-01` |
| `7` | `2.761849939757e+03` | `3.275173816 m` | `47.697840254°` | `14.572931326` | `1.000000000` | `3.435973836800e-07` | `7.186375511351e-01` |
| `8` | `2.760833396858e+03` | `3.274470151 m` | `48.004257828°` | `14.472060712` | `1.000000000` | `1.099511627776e-07` | `1.135704833565e-01` |
| `9` | `2.760404994849e+03` | `3.315460712 m` | `47.667619380°` | `14.489052503` | `1.000000000` | `3.518437208883e-08` | `3.155229240242e-01` |
| `10` | `2.760222398875e+03` | `3.314490959 m` | `47.812483107°` | `14.444576809` | `1.000000000` | `1.125899906843e-08` | `5.505986763286e-02` |
| `11` | `2.760144204418e+03` | `3.332288460 m` | `47.655233132°` | `14.453752006` | `1.000000000` | `3.602879701896e-09` | `1.416386551997e-01` |
| `12` | `2.760110510343e+03` | `3.331490507 m` | `47.723636687°` | `14.434215536` | `1.000000000` | `1.152921504607e-09` | `2.758072851182e-02` |
| `13` | `2.760095930011e+03` | `3.339171469 m` | `47.648392724°` | `14.439151432` | `1.000000000` | `3.689348814742e-10` | `6.453823370326e-02` |
| `14` | `2.760089589667e+03` | `3.338625073 m` | `47.680789087°` | `14.430547048` | `1.000000000` | `1.180591620717e-10` | `1.399342982375e-02` |
| `15` | `2.760086820265e+03` | `3.341938322 m` | `47.644340949°` | `14.433178139` | `1.000000000` | `1.000000000000e-10` | `2.975442020323e-02` |
| `16` | `2.760085604642e+03` | `3.341597094 m` | `47.659730932°` | `14.429371745` | `1.000000000` | `1.000000000000e-10` | `7.121657111626e-03` |
| `17` | `2.760085068380e+03` | `3.343029031 m` | `47.641955832°` | `14.430760989` | `1.000000000` | `1.000000000000e-10` | `1.385568364011e-02` |
| `18` | `2.760084830530e+03` | `3.342827292 m` | `47.649283852°` | `14.429068996` | `1.000000000` | `1.000000000000e-10` | `3.619478699865e-03` |
| `19` | `2.760084724442e+03` | `3.343448068 m` | `47.640579445°` | `14.429796324` | `1.000000000` | `1.000000000000e-10` | `6.509088167272e-03` |
| `20` | `2.760084676839e+03` | `3.343333051 m` | `47.644074636°` | `14.429040570` | `1.000000000` | `1.000000000000e-10` | `1.833861863991e-03` |
| `21` | `2.760084655345e+03` | `3.343603168 m` | `47.639800269°` | `14.429418591` | `1.000000000` | `1.000000000000e-10` | `3.081640853351e-03` |
| `22` | `2.760084645578e+03` | `3.343539272 m` | `47.641468533°` | `14.429079479` | `1.000000000` | `1.000000000000e-10` | `9.253536816211e-04` |
| `23` | `2.760084641110e+03` | `3.343657266 m` | `47.639365529°` | `14.429274709` | `1.000000000` | `1.000000000000e-10` | `1.468703997959e-03` |
| `24` | `2.760084639053e+03` | `3.343622466 m` | `47.640162296°` | `14.429121936` | `1.000000000` | `1.000000000000e-10` | `4.651782072918e-04` |
| `25` | `2.760084638099e+03` | `3.343674209 m` | `47.639125839°` | `14.429222242` | `1.000000000` | `1.000000000000e-10` | `7.042199551791e-04` |
| `26` | `2.760084637655e+03` | `3.343655543 m` | `47.639506444°` | `14.429153133` | `1.000000000` | `1.000000000000e-10` | `2.329868818189e-04` |
| `27` | `2.760084637446e+03` | `3.343678330 m` | `47.638995059°` | `14.429204418` | `1.000000000` | `1.000000000000e-10` | `3.393306470414e-04` |
| `28` | `2.760084637347e+03` | `3.343668438 m` | `47.639176770°` | `14.429173067` | `1.000000000` | `1.000000000000e-10` | `1.162740202375e-04` |
| `29` | `2.760084637300e+03` | `3.343678505 m` | `47.638924091°` | `14.429199183` | `1.000000000` | `1.000000000000e-10` | `1.642866133701e-04` |
| `30` | `2.760084637277e+03` | `3.343673314 m` | `47.639010772°` | `14.429184907` | `1.000000000` | `1.000000000000e-10` | `5.785454023089e-05` |

Todos los pesos permanecen en uno.

El optimizador reduce el Mahalanobis del cierre falso deformando el resto del grafo.

#### Historial de Huber mediante IRLS

| Iteración | Coste robusto | RMSE posición | RMSE angular | Mahalanobis falso | Peso falso | Peso cierre correcto | Factores atenuados | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1` | `3.218016215880e+02` | `0.192478988 m` | `2.198201693°` | `310.228091696` | `0.003223434714` | `0.170794146` | `2` | `3.200000000000e-04` | `7.749306255014e-01` |
| `2` | `3.204769491965e+02` | `0.177398372 m` | `2.029887127°` | `310.398166805` | `0.003221668511` | `0.309450462` | `2` | `1.024000000000e-04` | `2.586795448530e-01` |
| `3` | `3.198561191801e+02` | `0.158587499 m` | `1.941738104°` | `311.123125706` | `0.003214161589` | `0.546860022` | `2` | `3.276800000000e-05` | `1.250338090605e-01` |
| `4` | `3.195174710842e+02` | `0.147628045 m` | `1.886912837°` | `311.597007618` | `0.003209273438` | `0.955786302` | `2` | `1.048576000000e-05` | `7.723701509504e-02` |
| `5` | `3.194069318066e+02` | `0.141860863 m` | `1.855129091°` | `311.873903070` | `0.003206424103` | `1.000000000` | `1` | `3.355443200000e-06` | `4.495695341638e-02` |
| `6` | `3.194065401845e+02` | `0.141499753 m` | `1.850815682°` | `311.907622689` | `0.003206077464` | `1.000000000` | `1` | `1.073741824000e-06` | `3.379986120797e-03` |
| `7` | `3.194065396011e+02` | `0.141492580 m` | `1.850361778°` | `311.910665418` | `0.003206046188` | `1.000000000` | `1` | `3.435973836800e-07` | `1.749912606158e-04` |
| `8` | `3.194065395920e+02` | `0.141491398 m` | `1.850306951°` | `311.911022297` | `0.003206042520` | `1.000000000` | `1` | `1.099511627776e-07` | `2.247149424488e-05` |
| `9` | `3.194065395918e+02` | `0.141491220 m` | `1.850300181°` | `311.911066407` | `0.003206042067` | `1.000000000` | `1` | `3.518437208883e-08` | `2.974996074777e-06` |

En cada iteración se recalculan:

```text
residuos

Mahalanobis

pesos robustos

información efectiva

Hessiana

gradiente
```

#### Valores de los kernels

La siguiente tabla evalúa las funciones en varios residuos normalizados.

| $r$ | LS $\rho$ | Huber $\rho$ | Cauchy $\rho$ | Tukey $\rho$ | Geman-McClure $\rho$ | Huber $w$ | Cauchy $w$ | Tukey $w$ | GM $w$ |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.0` | `0.000000000` | `0.000000000` | `0.000000000` | `0.000000000` | `0.000000000` | `1.000000000` | `1.000000000` | `1.000000000` | `1.000000000` |
| `0.5` | `0.125000000` | `0.125000000` | `0.111571776` | `0.096354167` | `0.100000000` | `1.000000000` | `0.800000000` | `0.562500000` | `0.640000000` |
| `1.0` | `0.500000000` | `0.500000000` | `0.346573590` | `0.166666667` | `0.250000000` | `1.000000000` | `0.500000000` | `0.000000000` | `0.250000000` |
| `2.0` | `2.000000000` | `1.500000000` | `0.804718956` | `0.166666667` | `0.400000000` | `0.500000000` | `0.200000000` | `0.000000000` | `0.040000000` |
| `5.0` | `12.500000000` | `4.500000000` | `1.629048269` | `0.166666667` | `0.480769231` | `0.200000000` | `0.038461538` | `0.000000000` | `0.001479290` |
| `10.0` | `50.000000000` | `9.500000000` | `2.307560258` | `0.166666667` | `0.495049505` | `0.100000000` | `0.009900990` | `0.000000000` | `0.000098030` |

La pérdida cuadrática crece sin límite como $r^2$.

Huber pasa de crecimiento cuadrático a lineal.

Cauchy, Tukey y Geman-McClure reducen todavía más la influencia de residuos grandes.

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Poses | `16` |
| Odometrías | `15` |
| Factores totales | `18` |
| Dimensión del estado | `48` |
| Estados didácticos | `108` |
| Iteraciones limpias | `5` |
| Iteraciones cuadráticas | `30` |
| Iteraciones robustas | `9` |
| RMSE inicial | `0.186802465 m` |
| RMSE limpio | `0.098189293 m` |
| RMSE cuadrático | `3.343673314 m` |
| RMSE robusto | `0.141491220 m` |
| RMSE angular inicial | `2.611627639°` |
| RMSE angular cuadrático | `47.639010772°` |
| RMSE angular robusto | `1.850300181°` |
| Mahalanobis falso inicial | `323.092077504` |
| Mahalanobis falso final | `311.911066407` |
| Peso falso inicial | `0.003095092915` |
| Peso falso final | `0.003206042067` |
| Peso cierre correcto | `1.000000000000` |
| Coste cuadrático inicial | `52259.064346393337` |
| Coste cuadrático final | `2760.084637277431` |
| Coste robusto inicial | `333.477952388201` |
| Coste robusto final | `319.406539591819` |
| Forma de $J$ | `(54, 48)` |
| Forma de $H$ | `(48, 48)` |
| Convergencia cuadrática | `sí` |
| Convergencia robusta | `sí` |

La conclusión del código es:

```text
sin el outlier:
la trayectoria se ajusta correctamente

con mínimos cuadrados:
la arista falsa conserva peso uno
y deforma todo el pose graph

con Huber:
la arista falsa recibe un peso muy pequeño
y la solución permanece cerca de la referencia

la robustez limita el daño,
pero no convierte el factor falso en correcto
```

---

### 6.7.46. Resultado visual

![Funciones robustas: mínimos cuadrados frente a Huber](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/07_funciones_robustas.png)

La imagen compara el mismo pose graph bajo dos objetivos diferentes.

#### Resultado sin función robusta

El panel no robusto muestra que el cierre falso conserva peso uno.

El optimizador intenta satisfacerlo desplazando y girando muchas poses.

La trayectoria resultante se aleja claramente de la geometría real y de la referencia sin outlier.

#### Resultado con Huber

El panel robusto muestra la misma inicialización y la misma arista falsa.

La diferencia es que Huber reduce su peso aproximadamente a:

```math
w_{\mathrm{falso}}
=
0.003206
```

El cierre correcto conserva peso uno y la solución permanece próxima a la trayectoria limpia.

#### Curvas de penalización, influencia y peso

Las gráficas comparan:

```text
mínimos cuadrados

Huber

Cauchy

Tukey

Geman-McClure
```

La pérdida cuadrática crece rápidamente.

Huber limita la influencia sin desconectar completamente el factor.

Los kernels redescendentes reducen todavía más el peso de errores grandes.

El mensaje visual principal es:

```text
mismo grafo

misma arista falsa

mínimos cuadrados:
el outlier domina

Huber:
el outlier pierde influencia
```

---

### 6.7.47. Vídeo o demostración visual

[07_funciones_robustas.webm](https://github.com/user-attachments/assets/dea489e7-bda0-4c8a-8111-b8d48c9a4424)

El vídeo graba toda la demostración desde la creación de la trayectoria hasta la comparación final.

Primero aparece la trayectoria real.

Después se incorporan progresivamente:

```text
las 16 poses

las 15 odometrías

el prior sobre x0

el cierre correcto
```

La odometría genera una estimación inicial con deriva.

A continuación se añade el cierre falso:

```text
x3 ───────── x11
```

La animación muestra su gran discrepancia inicial:

```text
Mahalanobis:
323.092078
```

#### Optimización cuadrática

La primera optimización fija:

```math
w_i=1
```

para todos los factores.

Durante cada iteración aparecen:

```text
coste cuadrático

RMSE de posición

RMSE angular

Mahalanobis del falso factor

peso del falso factor

damping

norma del incremento
```

La trayectoria se deforma progresivamente para reducir el falso cierre.

El resultado final alcanza:

```text
RMSE posición:
3.343673 m

RMSE angular:
47.639011°
```

#### Reinicio y optimización robusta

La animación vuelve exactamente a la misma estimación inicial.

Se introduce el kernel de Huber y comienza IRLS.

En cada iteración se recalculan:

```text
residuos

Mahalanobis

pesos

información efectiva

Hessiana

gradiente
```

El falso factor recibe un peso próximo a:

```text
0.0032
```

El cierre correcto conserva:

```text
1.0000
```

La trayectoria robusta converge a:

```text
RMSE posición:
0.141491 m

RMSE angular:
1.850300°
```

#### Curvas de los kernels

El vídeo dibuja progresivamente:

```text
pérdida ρ(r)

influencia ψ(r)

peso w(r)
```

para mínimos cuadrados, Huber, Cauchy, Tukey y Geman-McClure.

Esto permite observar que:

```text
mínimos cuadrados:
peso constante

Huber:
peso uno cerca del origen
y decrecimiento inverso después del umbral

Cauchy y Geman-McClure:
peso suave y redescendente

Tukey:
peso cero fuera de su intervalo
```

#### Comparación final

El vídeo termina mostrando simultáneamente:

```text
trayectoria real

estimación inicial

referencia sin outlier

solución cuadrática

solución robusta

cierre correcto

cierre falso

peso final de ambos cierres

curvas de pérdida, influencia y peso

historial de convergencia
```

El mensaje final es:

```text
mínimos cuadrados
confía plenamente en todos los factores

una arista falsa
puede deformar todo el grafo

Huber reduce su influencia

la verificación de asociaciones
sigue siendo la primera defensa
```

### 6.7.48. Resumen rápido

- Los mínimos cuadrados penalizan el error al cuadrado.
- Un residuo grande puede dominar el coste.
- Un outlier no es simplemente ruido gaussiano grande.
- Una asociación falsa crea una restricción inexistente.
- Una función robusta sustituye la pérdida cuadrática.
- Los M-estimadores minimizan una suma de pérdidas robustas.
- La función de influencia es la derivada de la pérdida.
- El peso es influencia dividida por residuo.
- En mínimos cuadrados todos los pesos son uno.
- El residuo debe normalizarse mediante su incertidumbre.
- Mahalanobis produce una discrepancia adimensional.
- Huber es cuadrática cerca de cero.
- Huber es lineal para residuos grandes.
- La influencia de Huber está limitada.
- Su peso decrece como \(\delta/|r|\).
- Huber es convexa.
- Cauchy reduce más los residuos grandes.
- Tukey puede asignar peso cero.
- Geman-McClure es redescendente.
- Las pérdidas redescendentes son no convexas.
- El parámetro de escala define el inicio de la robustez.
- Una escala grande se parece a mínimos cuadrados.
- Una escala pequeña reduce incluso inliers.
- IRLS actualiza pesos en cada iteración.
- El peso robusto multiplica la información.
- Hessiana y gradiente deben usar el mismo peso.
- El coste robusto debe utilizarse para aceptar pasos.
- Hard rejection utiliza pesos cero o uno.
- La robustez no reemplaza el gating.
- La robustez no reemplaza RANSAC.
- La robustez no corrige la identidad de una asociación.
- Los loop closures falsos son especialmente peligrosos.
- Un kernel limita su influencia.
- Switchable constraints añaden una variable de activación.
- DCS escala dinámicamente la covarianza.
- Max-mixtures representan hipótesis de ruido.
- Graduated non-convexity facilita pérdidas no convexas.
- Los objetos dinámicos pueden producir outliers.
- La calibración errónea puede producir residuos sistemáticos.
- Conviene mostrar pesos por factor.
- Conviene separar costes por tipo de arista.
- La referencia sin outlier permite evaluar el daño.
- La misma inicialización debe usarse en ambas comparaciones.
- La figura debe compartir los mismos límites de ejes.
- La curva de pérdida explica el comportamiento.
- La curva de influencia explica la fuerza ejercida.
- La curva de peso explica el escalado del factor.
- El RMSE robusto debería mejorar frente al cuadrático.
- Los inliers deben conservar peso próximo a uno.
- La defensa principal sigue siendo evitar factores falsos.

---

### 6.7.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa los outliers dentro del sistema completo |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Aplica kernels a restricciones pose-pose |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Los cierres falsos motivan la robustez |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam) | Aplica kernels a factores pose-landmark |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-error-de-observaci%C3%B3n-pose-landmark) | Proporciona el residuo que será robustificado |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#66-asociaci%C3%B3n-de-datos) | Evita crear factores falsos |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Define factores y aristas |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Introduce el objetivo cuadrático |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Normaliza los errores |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Resuelve el objetivo robusto |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Construye Hessiana y gradiente |
| Robust kernels | Nombre general de las funciones de pérdida robusta |
| Huber | Kernel convexo de influencia limitada |
| Cauchy | Kernel redescendente suave |
| Tukey | Kernel con peso cero fuera del umbral |
| Geman-McClure | Kernel redescendente no convexo |
| IRLS | Implementación iterativa mediante pesos |
| RANSAC | Rechazo geométrico previo a la optimización |
| Gating | Rechazo estadístico de candidatos |
| Switchable constraints | Variables que activan o desactivan factores |
| Dynamic Covariance Scaling | Escalado dinámico de información |
| Max-mixtures | Modelo de múltiples hipótesis de ruido |
| Graduated non-convexity | Continuación para pérdidas difíciles |
| ORB-SLAM3 | Utiliza verificación y robustez frente a outliers |
| OpenCV | Proporciona RANSAC y estimadores robustos |
| ICP robusto | Reduce correspondencias incorrectas |
| Scan matching | Necesita rechazo de correspondencias falsas |
| Bundle adjustment robusto | Aplica kernels al error de reproyección |
| SLAM semántico | Debe tratar detecciones incorrectas y objetos móviles |
| Sensores dinámicos | Generan residuos no compatibles con mapa estático |
| Estimación robusta | Marco estadístico general del apartado |

---

### 6.7.50. Siguiente lectura recomendada

Después de comprender las funciones robustas, la continuidad natural es:

```text
medición
→ residuo

residuo e incertidumbre
→ Mahalanobis

Mahalanobis
→ pérdida robusta

pérdida
→ influencia

influencia
→ peso

peso
→ sistema lineal robusto

sistema robusto
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **IRLS en detalle**  
   Para derivar la actualización de pesos y el sistema equivalente.

2. **Switchable constraints**  
   Para modelar explícitamente la activación de restricciones.

3. **Dynamic Covariance Scaling**  
   Para estudiar pose graph SLAM con loop closures falsos.

4. **Max-mixtures**  
   Para representar modelos de ruido multimodales.

5. **Graduated non-convexity**  
   Para optimizar kernels redescendentes con mayor estabilidad.

6. **RANSAC y asociación de datos**  
   Para evitar que los outliers lleguen al back-end.

7. **Bundle adjustment robusto**  
   Para aplicar kernels al error de reproyección.

8. **SLAM con objetos dinámicos**  
   Para separar cambios reales del entorno y errores de medición.

> **Idea de continuidad:**  
> Las funciones robustas modifican la forma en que el optimizador interpreta los residuos. Los errores pequeños conservan el comportamiento de mínimos cuadrados, mientras que los errores grandes pierden influencia. Esto protege la solución frente a mediciones atípicas, pero no sustituye la detección de asociaciones falsas. En un sistema de SLAM real, la verificación geométrica evita factores incorrectos y los kernels robustos actúan como una segunda línea de defensa.

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

El SLAM multi-robot estudia cómo varios robots pueden construir mapas de forma cooperativa.

Cada robot puede comenzar en un sistema de coordenadas diferente.

Por ejemplo:

```text
robot A:
construye un mapa en el marco WA

robot B:
construye un mapa en el marco WB
```

Mientras no exista una relación entre ambos marcos, los dos mapas permanecen separados.

Cada robot puede optimizar correctamente su propio grafo, pero todavía no se conoce cómo colocar un mapa respecto al otro.

La fusión comienza cuando los robots detectan:

- un lugar común;
- un landmark compartido;
- una observación relativa entre robots;
- una pose reconocida por ambos;
- una transformación estimada mediante matching;
- una comunicación directa con medición relativa.

La restricción inter-robot permite estimar:

```math
T_{W_AW_B}
```

o, equivalentemente:

```math
T_{W_BW_A}
```

Esta transformación conecta los dos sistemas de coordenadas.

Una vez añadida al grafo, la optimización puede alinear ambas trayectorias y construir un mapa común.

```mermaid
flowchart LR
    A["Robot A<br/>grafo GA"]
    B["Robot B<br/>grafo GB"]
    CA["Candidatos de lugares A"]
    CB["Candidatos de lugares B"]
    M["Matching inter-robot"]
    V["Verificación geométrica"]
    E["Restricción inter-robot"]
    G["Grafo global"]
    O["Optimización conjunta"]
    F["Mapa fusionado"]

    A --> CA
    B --> CB
    CA --> M
    CB --> M
    M --> V
    V --> E
    E --> G
    A --> G
    B --> G
    G --> O
    O --> F
```

La idea central es:

```text
cada robot construye un grafo local

los grafos viven en marcos distintos

una observación compartida
estima la transformación entre marcos

la restricción inter-robot
conecta ambos grafos

la optimización conjunta
produce un mapa común
```

---

### 6.8.1. Idea general

En SLAM de un único robot, todas las poses pertenecen normalmente al mismo sistema global.

En SLAM multi-robot pueden existir varios sistemas locales:

```math
W_0,
W_1,
\ldots,
W_R
```

Cada robot:

```math
r
```

mantiene una trayectoria:

```math
X^{(r)}
=
\left\{
x_0^{(r)},
x_1^{(r)},
\ldots,
x_{N_r}^{(r)}
\right\}
```

y un conjunto de factores locales:

```math
\mathcal{F}^{(r)}
```

La fusión requiere factores que conecten variables de robots diferentes.

---

### 6.8.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir SLAM multi-robot;
2. distinguir mapa local y mapa global;
3. distinguir marco de robot y marco compartido;
4. representar dos grafos separados;
5. identificar variables pertenecientes a robots distintos;
6. definir una restricción inter-robot;
7. estimar una transformación entre mapas;
8. invertir una transformación entre marcos;
9. componer transformaciones;
10. interpretar una observación pose-pose inter-robot;
11. interpretar un landmark compartido;
12. comprender el problema de gauge;
13. decidir qué marco se fija;
14. entender la alineación rígida 2D;
15. entender la alineación rígida 3D;
16. distinguir alineación y optimización conjunta;
17. comprender el efecto de una única restricción inter-robot;
18. comprender el efecto de varias restricciones;
19. reconocer configuraciones degeneradas;
20. detectar restricciones inter-robot falsas;
21. aplicar funciones robustas;
22. relacionar asociación de datos y fusión;
23. relacionar loop closure y encuentro de robots;
24. interpretar la covarianza de una transformación;
25. propagar incertidumbre entre mapas;
26. construir un grafo global;
27. distinguir arquitectura centralizada;
28. distinguir arquitectura descentralizada;
29. distinguir arquitectura distribuida;
30. comprender el papel de la comunicación;
31. reconocer problemas de latencia;
32. reconocer problemas de ancho de banda;
33. entender la consistencia de identificadores;
34. entender la sincronización temporal;
35. interpretar submapas;
36. comprender el intercambio de keyframes;
37. comprender el intercambio de descriptores;
38. comprender la privacidad de mapas;
39. relacionar el tema con ROS2;
40. reconocer errores comunes;
41. comparar fusión temprana y tardía;
42. interpretar métricas de alineación;
43. interpretar métricas de trayectoria;
44. interpretar conectividad del grafo;
45. preparar el código del apartado;
46. interpretar la figura antes/después;
47. planificar la animación;
48. resumir la fusión paso a paso;
49. conectar con otras páginas;
50. preparar la siguiente lectura.

---

### 6.8.3. Dos robots, dos grafos

Supongamos dos robots:

```text
robot A

robot B
```

El robot A construye:

```math
G_A
=
\left(
V_A,
E_A
\right)
```

El robot B construye:

```math
G_B
=
\left(
V_B,
E_B
\right)
```

Inicialmente:

```math
V_A\cap V_B
=
\varnothing
```

y no existe ninguna arista entre ambos conjuntos.

El grafo global es simplemente una unión desconectada:

```math
G
=
G_A
\cup
G_B
```

---

### 6.8.4. Grafo desconectado

Antes de detectar una relación común:

```text
x0A ─ x1A ─ x2A ─ x3A

x0B ─ x1B ─ x2B ─ x3B
```

Los dos componentes son independientes.

Cada uno puede tener su propio prior.

Sin una restricción inter-robot, no existe información para determinar la posición relativa de un mapa respecto al otro.

---

### 6.8.5. Sistemas de referencia locales

El robot A puede utilizar:

```math
W_A
```

El robot B puede utilizar:

```math
W_B
```

Una pose de A se representa como:

```math
T_{W_AA_i}
```

Una pose de B se representa como:

```math
T_{W_BB_j}
```

Las dos matrices no pueden compararse directamente porque están expresadas en marcos diferentes.

---

### 6.8.6. Transformación entre mapas

Para expresar el mapa B en el marco de A se necesita:

```math
T_{W_AW_B}
```

Entonces:

```math
T_{W_AB_j}
=
T_{W_AW_B}
T_{W_BB_j}
```

Esta ecuación transforma cada pose del robot B al sistema del robot A.

---

### 6.8.7. Transformación inversa

La transformación contraria es:

```math
T_{W_BW_A}
=
T_{W_AW_B}^{-1}
```

Por tanto:

```math
T_{W_BA_i}
=
T_{W_BW_A}
T_{W_AA_i}
```

La dirección elegida debe mantenerse coherente.

---

### 6.8.8. Restricción inter-robot

Una restricción inter-robot conecta una pose de A con una pose de B.

```math
z_{ij}^{AB}
```

puede representar:

```math
T_{A_iB_j}
```

El factor conecta:

```math
x_i^{(A)}
\longleftrightarrow
x_j^{(B)}
```

y su residuo compara la medición con la predicción del estado actual.

---

### 6.8.9. Predicción inter-robot

Si todas las poses se expresan en un marco global común:

```math
T_{WA_i}
```

y:

```math
T_{WB_j}
```

la predicción relativa es:

```math
\hat T_{A_iB_j}
=
T_{WA_i}^{-1}
T_{WB_j}
```

El residuo puede definirse mediante:

```math
E_{ij}
=
\left(
Z_{ij}^{AB}
\right)^{-1}
\hat T_{A_iB_j}
```

En 2D se transforma posteriormente en un vector de error:

```math
e_{ij}
=
\operatorname{Log}
\left(
E_{ij}
\right)
```

---

### 6.8.10. Restricción mediante lugar común

Los robots no necesitan verse físicamente.

Pueden reconocer el mismo lugar en momentos diferentes.

```text
robot A:
observa una plaza

robot B:
observa la misma plaza más tarde
```

El reconocimiento produce un candidato.

La verificación geométrica estima una transformación relativa.

Esa transformación se convierte en una arista inter-robot.

---

### 6.8.11. Encuentro directo entre robots

Otra posibilidad es un encuentro directo.

Los robots pueden estimar su pose relativa mediante:

- visión;
- LiDAR;
- UWB;
- marcadores;
- AprilTags;
- odometría visual compartida;
- sensores de rango;
- detección mutua.

La medición puede ser:

```math
z_{ij}^{AB}
=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
```

---

### 6.8.12. Landmark compartido

Los robots también pueden observar un mismo landmark.

```text
robot A:
x_i^A ─ l_k

robot B:
x_j^B ─ l_k
```

El landmark compartido conecta indirectamente los dos subgrafos.

En un grafo conjunto:

```math
x_i^A
\longleftrightarrow
l_k
\longleftrightarrow
x_j^B
```

---

### 6.8.13. Identificadores de landmarks

El problema principal es saber si dos observaciones corresponden al mismo landmark físico.

Los robots pueden utilizar:

- identificadores explícitos;
- descriptores visuales;
- geometría;
- semántica;
- posición aproximada;
- historial compartido.

Una identidad incorrecta produce una restricción falsa entre mapas.

---

### 6.8.14. Asociación de datos inter-robot

La asociación inter-robot compara elementos generados por sistemas diferentes.

Puede operar sobre:

```text
keypoints

keyframes

submapas

landmarks

nubes de puntos

lugares completos

objetos semánticos
```

La asociación debe considerar que los marcos iniciales no están alineados.

---

### 6.8.15. Descriptores invariantes

Antes de conocer la transformación entre mapas conviene utilizar descriptores que no dependan fuertemente del marco global.

Ejemplos conceptuales:

- descriptores visuales locales;
- bag of words;
- descriptores globales de imagen;
- histogramas de scan;
- descriptores de submapa;
- relaciones internas entre landmarks.

Después se realiza la verificación geométrica.

---

### 6.8.16. Alineación rígida 2D

En un entorno plano, la transformación entre mapas puede representarse mediante:

```math
T_{W_AW_B}
=
\begin{bmatrix}
R(\phi)&t\\
0&1
\end{bmatrix}
```

donde:

```math
R(\phi)
=
\begin{bmatrix}
\cos\phi&-\sin\phi\\
\sin\phi&\cos\phi
\end{bmatrix}
```

y:

```math
t
=
\begin{bmatrix}
t_x\\
t_y
\end{bmatrix}
```

---

### 6.8.17. Correspondencias de puntos

Supongamos correspondencias:

```math
p_k^{A}
\longleftrightarrow
p_k^{B}
```

Se busca:

```math
R,
t
```

que minimicen:

```math
F(R,t)
=
\sum_k
\left\|
p_k^A
-
\left(
Rp_k^B+t
\right)
\right\|_2^2
```

Con suficientes puntos no degenerados, la transformación puede estimarse mediante SVD.

---

### 6.8.18. Centroides

Los centroides son:

```math
\bar p^A
=
\frac{1}{N}
\sum_k p_k^A
```

```math
\bar p^B
=
\frac{1}{N}
\sum_k p_k^B
```

Los puntos centrados son:

```math
q_k^A
=
p_k^A-\bar p^A
```

```math
q_k^B
=
p_k^B-\bar p^B
```

---

### 6.8.19. Matriz de correlación

La matriz de correlación puede construirse como:

```math
H
=
\sum_k
q_k^B
\left(
q_k^A
\right)^T
```

Su descomposición es:

```math
H
=
U\Sigma V^T
```

La rotación estimada es:

```math
R
=
VU^T
```

con corrección de reflexión cuando sea necesario.

---

### 6.8.20. Traslación estimada

Una vez obtenida la rotación:

```math
t
=
\bar p^A
-
R\bar p^B
```

La transformación inicial queda determinada.

Esta alineación puede utilizarse para inicializar la optimización conjunta.

---

### 6.8.21. Alineación a partir de poses

Si se conocen poses correspondientes:

```math
x_i^A
\longleftrightarrow
x_j^B
```

cada par proporciona una estimación de la transformación entre mapas.

En matrices:

```math
T_{W_AW_B}^{(ij)}
=
T_{W_AA_i}
T_{A_iB_j}
T_{W_BB_j}^{-1}
```

Varias estimaciones pueden combinarse de forma robusta.

---

### 6.8.22. Una sola restricción

En 2D, una medición pose-pose completa puede determinar una transformación rígida entre dos mapas.

Sin embargo, una única restricción es frágil.

Puede contener:

- ruido;
- ambigüedad;
- error de calibración;
- asociación falsa;
- geometría degenerada.

Por ello se prefieren varias restricciones consistentes.

---

### 6.8.23. Varias restricciones inter-robot

Con varias aristas:

```math
\mathcal{E}_{AB}
=
\left\{
e_0^{AB},
e_1^{AB},
\ldots,
e_K^{AB}
\right\}
```

la transformación se estima de forma redundante.

La optimización distribuye el error entre:

- poses de A;
- poses de B;
- transformación entre mapas;
- posibles landmarks compartidos.

---

### 6.8.24. Consistencia conjunta

Dos restricciones inter-robot pueden ser individualmente plausibles pero mutuamente incompatibles.

La composición alrededor de un ciclo debe aproximarse a la identidad.

Por ejemplo:

```math
T_{A_iB_j}
T_{B_jB_m}
T_{B_mA_n}
T_{A_nA_i}
\approx
I
```

Una discrepancia elevada indica inconsistencia.

---

### 6.8.25. Gauge freedom

Si no se fija ningún marco global, el grafo completo puede trasladarse y rotarse sin cambiar los residuos relativos.

En 2D existen tres grados de libertad globales:

```math
x
```

```math
y
```

```math
\theta
```

Debe fijarse un marco de referencia.

---

### 6.8.26. Elección del marco global

Una opción habitual es adoptar el marco del robot A:

```math
W=W_A
```

Entonces:

```math
T_{WW_A}
=
I
```

El mapa B se transforma hacia A.

Otra opción es utilizar un marco externo compartido.

---

### 6.8.27. Prior global

Puede fijarse la primera pose del robot A:

```math
x_0^A
```

mediante un prior fuerte.

Esto elimina la libertad de gauge global.

El robot B no necesita un prior absoluto independiente una vez conectado con A.

---

### 6.8.28. Dos priors incompatibles

Si ambos robots tienen priors absolutos incompatibles, la fusión puede quedar sobre-restringida.

Ejemplo:

```text
robot A:
cree comenzar en el origen

robot B:
también cree comenzar en el mismo origen

realidad:
sus orígenes físicos son distintos
```

Los priors deben interpretarse en sus marcos correctos.

---

### 6.8.29. Fusión de grafos

El grafo global puede escribirse como:

```math
G
=
\left(
V_A\cup V_B,
E_A\cup E_B\cup E_{AB}
\right)
```

donde:

```math
E_{AB}
```

contiene las restricciones inter-robot.

Antes de añadir:

```math
E_{AB}
```

el grafo tiene dos componentes conexas.

Después puede convertirse en un único componente.

---

### 6.8.30. Optimización conjunta

La solución global es:

```math
Y^*
=
\arg\min_Y
\left[
\sum_{i\in E_A}
F_i
+
\sum_{j\in E_B}
F_j
+
\sum_{k\in E_{AB}}
F_k
\right]
```

El estado incluye poses de ambos robots.

Opcionalmente incluye:

- landmarks;
- transformaciones de submapas;
- extrínsecas;
- escalas;
- relojes;
- variables de activación.

---

### 6.8.31. Alineación inicial y refinamiento

La fusión suele realizarse en dos fases.

#### Inicialización

Se estima una transformación aproximada:

```math
\hat T_{W_AW_B}
```

#### Refinamiento

Se añade la restricción al grafo y se optimizan las poses.

```text
alineación:
coloca aproximadamente los mapas

optimización:
reparte los errores y mejora la consistencia
```

---

### 6.8.32. Fusión de submapas

En lugar de intercambiar todas las poses, cada robot puede construir submapas.

Cada submapa tiene una pose:

```math
S_k^{(r)}
```

Las restricciones pueden conectar submapas completos.

Ventajas:

- menos variables;
- menor ancho de banda;
- optimización más compacta;
- intercambio incremental.

---

### 6.8.33. Fusión temprana

En una fusión temprana, los robots comparten información durante la exploración.

Ventajas:

- correcciones rápidas;
- coordinación;
- reducción temprana de deriva;
- planificación cooperativa.

Inconvenientes:

- dependencia de comunicación;
- mayor tráfico;
- sincronización más compleja.

---

### 6.8.34. Fusión tardía

En una fusión tardía, cada robot construye su mapa local y la unión se realiza después.

Ventajas:

- autonomía local;
- tolerancia a pérdida de comunicación;
- menor dependencia temporal.

Inconvenientes:

- mayor deriva acumulada;
- búsqueda global más difícil;
- posible inconsistencia entre mapas.

---

### 6.8.35. Arquitectura centralizada

Todos los robots envían información a un servidor.

El servidor:

- recibe keyframes;
- recibe restricciones;
- mantiene el grafo global;
- optimiza;
- devuelve correcciones.

Ventajas:

- visión completa;
- implementación clara;
- optimización global directa.

Inconvenientes:

- punto único de fallo;
- cuello de botella;
- consumo de ancho de banda.

---

### 6.8.36. Arquitectura descentralizada

Cada robot conserva su propio estado.

Los robots intercambian información con sus vecinos.

No existe un servidor central obligatorio.

El consenso puede requerir múltiples rondas de comunicación.

---

### 6.8.37. Arquitectura distribuida

En una arquitectura distribuida, la optimización se divide entre robots.

Cada robot actualiza variables locales y comparte información de frontera.

Pueden intercambiarse:

- estimaciones;
- gradientes;
- bloques de Hessiana;
- variables separadoras;
- transformaciones de submapa.

La implementación es más compleja.

---

### 6.8.38. Comunicación

La cooperación depende de qué se transmite.

Puede compartirse:

```text
trayectorias completas

keyframes

descriptores

landmarks

nubes de puntos

submapas

factores

matrices de información

solo candidatos de loop closure
```

El diseño debe equilibrar precisión y ancho de banda.

---

### 6.8.39. Latencia y mensajes fuera de orden

Una restricción inter-robot puede llegar tarde.

En ese momento:

- las poses ya han cambiado;
- el submapa puede haber sido marginalizado;
- los identificadores pueden haber sido renumerados;
- la covarianza puede haberse actualizado.

El sistema debe conservar referencias estables.

---

### 6.8.40. Sincronización temporal

Los robots pueden tener relojes diferentes.

Una medición directa entre robots requiere conocer:

```math
t_A
```

y:

```math
t_B
```

Si existe un desfase:

```math
\Delta t
```

la pose relativa puede asociarse a estados incorrectos.

La sincronización es especialmente importante cuando los robots se mueven rápidamente.

---

### 6.8.41. Incertidumbre de la transformación

La estimación:

```math
\hat T_{W_AW_B}
```

tiene covarianza.

Una restricción precisa debe tener mayor información.

Una coincidencia débil debe introducir una matriz de información menor.

No conviene tratar todas las fusiones como igualmente fiables.

---

### 6.8.42. Restricciones inter-robot falsas

Un falso lugar común puede conectar mapas incorrectamente.

Consecuencias:

- alineación errónea;
- rotación global incorrecta;
- deformación de ambos mapas;
- colapso de trayectorias;
- falsa proximidad entre regiones.

Se requieren:

- asociación de datos;
- verificación geométrica;
- RANSAC;
- consistencia de ciclos;
- kernels robustos.

---

### 6.8.43. Métricas de evaluación

La fusión puede evaluarse mediante:

- error de transformación entre mapas;
- RMSE de posición;
- RMSE angular;
- error de trayectoria absoluta;
- error relativo;
- error de landmarks;
- número de restricciones inter-robot;
- precision de asociaciones;
- recall de encuentros;
- tiempo hasta la fusión;
- ancho de banda;
- tamaño del grafo;
- tiempo de optimización.

---

### 6.8.44. Errores comunes

#### Comparar coordenadas de mapas distintos directamente

Las poses no pertenecen al mismo marco.

#### Sumar traslaciones sin rotarlas

La composición de transformaciones no es una suma vectorial simple.

#### Utilizar la transformación en sentido inverso

Se aplica:

```math
T_{W_BW_A}
```

cuando se necesitaba:

```math
T_{W_AW_B}
```

#### No fijar el gauge global

La Hessiana conserva direcciones nulas.

#### Mantener dos priors absolutos incompatibles

Los mapas quedan artificialmente forzados.

#### Confundir pose del robot y transformación entre mapas

Son variables con significados diferentes.

#### Alinear solo los puntos y olvidar las orientaciones

Las poses requieren consistencia angular.

#### No normalizar ángulos

Los residuos cercanos a $\pm\pi$ se calculan mal.

#### Utilizar una única correspondencia débil

La fusión queda expuesta a un falso positivo.

#### No verificar la transformación

El descriptor solo genera una hipótesis.

#### No utilizar RANSAC

Los outliers dominan la estimación inicial.

#### No comprobar consistencia de ciclos

Varias restricciones incompatibles pasan al grafo.

#### Aceptar todas las restricciones inter-robot con la misma información

Se ignora su calidad.

#### No aplicar robustez

Una arista falsa puede deformar ambos mapas.

#### Confiar solo en robustez

Un kernel no corrige la identidad falsa.

#### No distinguir marcos en los nombres

Variables de robots distintos se confunden.

#### Reutilizar identificadores de pose

`x3` puede referirse a dos robots diferentes.

#### No incluir el identificador del robot

Conviene utilizar nombres como:

```text
A_x3

B_x3
```

#### Fusionar mapas antes de tener una inicialización razonable

La optimización puede converger a un mínimo incorrecto.

#### No transformar covarianzas

La incertidumbre debe expresarse en el marco correspondiente.

#### Ignorar la correlación

Las estimaciones compartidas pueden no ser independientes.

#### Contar información dos veces

Compartir un submapa y además todos sus factores puede duplicar evidencia.

#### No controlar versiones

Un robot puede optimizar usando una copia antigua del mapa remoto.

#### No registrar la procedencia de cada factor

La depuración distribuida se vuelve difícil.

#### No conservar marcas temporales

Las mediciones directas se asocian a poses incorrectas.

#### No manejar mensajes duplicados

La misma arista se añade varias veces.

#### No detectar desconexiones de red

La arquitectura supone comunicación continua.

#### No permitir funcionamiento autónomo

Un robot queda bloqueado cuando pierde conexión.

#### No limitar el ancho de banda

Las nubes de puntos saturan la red.

#### Compartir datos densos innecesarios

Puede ser suficiente transmitir descriptores o submapas.

#### No proteger identificadores globales

Se crean colisiones entre robots.

#### No revisar calibraciones entre sensores

La restricción inter-robot incluye sesgos sistemáticos.

#### No revisar escalas en SLAM monocular

Dos mapas pueden tener escalas diferentes.

#### Aplicar solo una transformación rígida cuando existe escala desconocida

Puede ser necesaria una similitud:

```math
Sim(3)
```

#### No detectar degeneración geométrica

Puntos colineales pueden no determinar bien la rotación.

#### No medir el solapamiento

Una alineación con poca región común es inestable.

#### No comparar antes y después

La calidad de la fusión no queda cuantificada.

#### Evaluar solo el coste final

Un coste bajo puede corresponder a una fusión global incorrecta.

#### No mostrar el marco seleccionado

La interpretación visual queda ambigua.

#### No separar detección y optimización

La propuesta de encuentro se confunde con la fusión aceptada.

#### No marcar restricciones inter-robot

Deben distinguirse de la odometría local.

#### No comprobar conectividad

Puede seguir existiendo más de un componente.

#### No verificar que todos los robots quedan anclados

Un subgrafo puede permanecer libre.

#### No comprobar reproducibilidad

El ejemplo didáctico debe producir siempre la misma fusión.

---

### 6.8.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `08_multi_robot_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/08_multi_robot_slam.py)

El script construye un ejemplo determinista con dos robots.

Cada robot genera primero un pose graph local en su propio sistema de coordenadas:

```text
robot A:
A_x0 ─ A_x1 ─ ... ─ A_x9

robot B:
B_x0 ─ B_x1 ─ ... ─ B_x9
```

Antes de encontrar lugares comunes, los dos grafos forman dos componentes conexas independientes.

Después se crean cuatro candidatos inter-robot:

```text
c0:
A_x2 ↔ B_x2
correcto

c1:
A_x5 ↔ B_x5
correcto

c2:
A_x8 ↔ B_x8
correcto

c3:
A_x1 ↔ B_x7
alias perceptual falso
```

RANSAC utiliza los lugares compartidos para estimar la transformación:

```math
T_{W_AW_B}
```

La transformación inicial alinea el mapa del robot B con el marco del robot A.

Después se crean tres factores inter-robot y se optimiza el grafo conjunto mediante Levenberg-Marquardt.

El experimento contiene:

```text
2 robots

10 poses por robot

18 restricciones de odometría

1 prior global sobre A_x0

4 candidatos de lugares comunes

3 restricciones inter-robot aceptadas

1 candidato falso rechazado

20 poses

60 variables escalares

22 factores totales
```

Los parámetros deterministas son:

```python
SIGMAS_PRIOR = np.array([0.025, 0.025, np.deg2rad(0.8)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.065, 0.065, np.deg2rad(1.6)], dtype=float)
SIGMAS_INTER_ROBOT = np.array([0.11, 0.11, np.deg2rad(2.5)], dtype=float)
SIGMAS_INTER_ROBOT_FALSA = np.array([0.10, 0.10, np.deg2rad(2.0)], dtype=float)
DELTA_HUBER = 2.5
UMBRAL_RANSAC = 0.55
MIN_INLIERS_RANSAC = 3
MAX_ITERACIONES_LM = 18
DAMPING_INICIAL = 1e-3
EPSILON_JACOBIANO = 1e-6
TOLERANCIA_PASO = 1e-8


```

No se utilizan números aleatorios.

---

#### Transformación entre mapas

El mapa B se expresa inicialmente en su marco local:

```math
W_B
```

El mapa común utiliza el marco del robot A:

```math
W=W_A
```

Una pose de B se transforma mediante:

```math
T_{W_AB_j}
=
T_{W_AW_B}
T_{W_BB_j}
```

La predicción de una medición inter-robot es:

```math
\hat T_{A_iB_j}
=
T_{W_AA_i}^{-1}
T_{W_AB_j}
```

El residuo compara la predicción con la medición:

```math
E_{ij}
=
\left(
Z_{ij}^{AB}
\right)^{-1}
\hat T_{A_iB_j}
```

La discrepancia normalizada es:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

Los factores inter-robot utilizan Huber:

```math
w_i
=
\begin{cases}
1,
&
r_i\le\delta
\\
\frac{\delta}{r_i},
&
r_i>\delta
\end{cases}
```

con:

```math
\delta=2.5
```

---

### Funciones utilizadas

Las siguientes funciones pertenecen al script principal y realizan la creación de los grafos, la estimación geométrica, el cálculo de residuos, la optimización y las validaciones.

No se incluyen las funciones destinadas exclusivamente a preparar los fotogramas de la demostración ni el punto de entrada que abre la representación.


### 6.8.45.1. Geometría y transformaciones en $SE(2)$


Este bloque define las operaciones necesarias para componer, invertir y transformar poses entre los marcos de ambos robots.

#### Normalización angular

Normaliza un ángulo o array de ángulos al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo o array de ángulos al intervalo [-pi, pi)."""

    return (np.asarray(angulo) + pi) % (2.0 * pi) - pi
```

#### Validar pose

Valida una pose SE(2) almacenada como [x, y, theta].

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose SE(2) almacenada como [x, y, theta]."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe tener forma (3,), no {pose.shape}.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} contiene valores no finitos.")
    pose = pose.copy()
    pose[2] = float(normalizar_angulo(pose[2]))
    return pose
```

#### Validar trayectoria

Valida una trayectoria de poses SE(2).

```python
def validar_trayectoria(trayectoria, numero_poses=None, nombre="trayectoria"):
    """Valida una trayectoria de poses SE(2)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if numero_poses is not None and len(trayectoria) != numero_poses:
        raise ValueError(
            f"{nombre} debe tener {numero_poses} poses, no {len(trayectoria)}."
        )
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} contiene valores no finitos.")
    trayectoria = trayectoria.copy()
    trayectoria[:, 2] = normalizar_angulo(trayectoria[:, 2])
    return trayectoria
```

#### Matriz de rotación 2D

Devuelve la matriz de rotación plana asociada a un ángulo.

```python
def rotacion_2d(angulo):
    """Devuelve la matriz de rotación plana asociada a un ángulo."""

    return np.array(
        [[cos(float(angulo)), -sin(float(angulo))],
         [sin(float(angulo)), cos(float(angulo))]],
        dtype=float,
    )
```

#### Conversión de pose a matriz de $SE(2)$

Convierte [x, y, theta] en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte [x, y, theta] en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    matriz = np.eye(3, dtype=float)
    matriz[:2, :2] = rotacion_2d(theta)
    matriz[:2, 2] = [x, y]
    return matriz
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en [x, y, theta].

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en [x, y, theta]."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener forma (3, 3).")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz SE(2) contiene valores no finitos.")
    theta = atan2(matriz[1, 0], matriz[0, 0])
    return validar_pose([matriz[0, 2], matriz[1, 2], theta])
```

#### Composición de poses

Compone dos poses SE(2): T_ac = T_ab T_bc.

```python
def componer_poses_se2(pose_a, pose_b):
    """Compone dos poses SE(2): T_ac = T_ab T_bc."""

    return matriz_a_pose_se2(pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b))
```

#### Inversión de una pose

Calcula la pose inversa en SE(2).

```python
def invertir_pose_se2(pose):
    """Calcula la pose inversa en SE(2)."""

    return matriz_a_pose_se2(np.linalg.inv(pose_a_matriz_se2(pose)))
```

#### Movimiento relativo entre dos poses

Calcula la transformación relativa desde origen hasta destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula la transformación relativa desde origen hasta destino."""

    return componer_poses_se2(invertir_pose_se2(pose_origen), pose_destino)
```

#### Aplicación de un incremento local

Aplica un incremento local a una pose SE(2).

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica un incremento local a una pose SE(2)."""

    return componer_poses_se2(pose, validar_pose(incremento, "incremento"))
```

#### Transformación de una trayectoria completa

Expresa todas las poses de una trayectoria en otro marco.

```python
def transformar_trayectoria(trayectoria, transformacion):
    """Expresa todas las poses de una trayectoria en otro marco."""

    trayectoria = validar_trayectoria(trayectoria)
    transformacion = validar_pose(transformacion, "transformacion")
    return np.vstack(
        [componer_poses_se2(transformacion, pose) for pose in trayectoria]
    )
```

### 6.8.45.2. Incertidumbre y construcción de trayectorias locales


Estas funciones crean las trayectorias reales, las expresan en marcos locales diferentes y generan odometrías con deriva determinista.

#### Creación de una covarianza diagonal

Crea una matriz de covarianza diagonal a partir de desviaciones típicas.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una matriz de covarianza diagonal a partir de desviaciones típicas."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (3,) or np.any(sigmas <= 0.0):
        raise ValueError("Las sigmas deben ser tres valores positivos.")
    return np.diag(sigmas**2)
```

#### Cálculo de la matriz de información

Calcula la matriz de información como inversa de la covarianza.

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la matriz de información como inversa de la covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma (3, 3).")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Trayectorias globales reales

Crea dos trayectorias globales con tres lugares visitados por ambos robots.

```python
def crear_trayectorias_globales_reales():
    """Crea dos trayectorias globales con tres lugares visitados por ambos robots."""

    trayectoria_a = np.array(
        [
            [0.0, 0.0, np.deg2rad(0.0)],
            [1.45, 0.18, np.deg2rad(8.0)],
            [3.00, 0.80, np.deg2rad(22.0)],
            [4.25, 1.85, np.deg2rad(42.0)],
            [4.82, 3.18, np.deg2rad(72.0)],
            [4.40, 4.60, np.deg2rad(108.0)],
            [3.18, 5.38, np.deg2rad(150.0)],
            [1.82, 5.20, np.deg2rad(-166.0)],
            [0.60, 4.20, np.deg2rad(-126.0)],
            [0.08, 2.52, np.deg2rad(-96.0)],
        ],
        dtype=float,
    )

    trayectoria_b = np.array(
        [
            [7.00, -1.00, np.deg2rad(168.0)],
            [5.25, -0.18, np.deg2rad(158.0)],
            [3.00, 0.80, np.deg2rad(142.0)],
            [3.72, 1.92, np.deg2rad(112.0)],
            [4.48, 3.05, np.deg2rad(86.0)],
            [4.40, 4.60, np.deg2rad(76.0)],
            [3.52, 5.18, np.deg2rad(161.0)],
            [1.92, 5.37, np.deg2rad(-171.0)],
            [0.60, 4.20, np.deg2rad(-108.0)],
            [-0.28, 2.82, np.deg2rad(-96.0)],
        ],
        dtype=float,
    )

    return (
        validar_trayectoria(trayectoria_a, NUM_POSES_A, "trayectoria A real"),
        validar_trayectoria(trayectoria_b, NUM_POSES_B, "trayectoria B real"),
    )
```

#### Expresión en los marcos locales

Expresa cada trayectoria en el marco de su primera pose.

```python
def expresar_trayectorias_en_marcos_locales(trayectoria_a_global, trayectoria_b_global):
    """Expresa cada trayectoria en el marco de su primera pose."""

    trayectoria_a_global = validar_trayectoria(trayectoria_a_global, NUM_POSES_A)
    trayectoria_b_global = validar_trayectoria(trayectoria_b_global, NUM_POSES_B)

    transformacion_global_a = trayectoria_a_global[0]
    transformacion_global_b = trayectoria_b_global[0]

    trayectoria_a_local = transformar_trayectoria(
        trayectoria_a_global,
        invertir_pose_se2(transformacion_global_a),
    )
    trayectoria_b_local = transformar_trayectoria(
        trayectoria_b_global,
        invertir_pose_se2(transformacion_global_b),
    )

    transformacion_a_b = calcular_movimiento_relativo(
        transformacion_global_a,
        transformacion_global_b,
    )

    return {
        "trajectory_a_local": trayectoria_a_local,
        "trajectory_b_local": trayectoria_b_local,
        "transform_a_b_true": transformacion_a_b,
        "transform_global_a": transformacion_global_a,
        "transform_global_b": transformacion_global_b,
    }
```

#### Mediciones de odometría con deriva

Crea odometrías con sesgo determinista para un robot.

```python
def crear_mediciones_odometria(trayectoria_local, robot):
    """Crea odometrías con sesgo determinista para un robot."""

    trayectoria_local = validar_trayectoria(trayectoria_local)
    robot = str(robot).upper()
    if robot not in {"A", "B"}:
        raise ValueError("El robot debe ser A o B.")

    mediciones = []
    for indice in range(len(trayectoria_local) - 1):
        verdadera = calcular_movimiento_relativo(
            trayectoria_local[indice], trayectoria_local[indice + 1]
        )
        signo = 1.0 if robot == "A" else -1.0
        ruido = np.array(
            [
                signo * (0.012 + 0.004 * (indice % 3)),
                0.010 * np.sin(0.9 * indice + (0.2 if robot == "B" else 0.0)),
                np.deg2rad(signo * (0.22 + 0.05 * (indice % 4))),
            ],
            dtype=float,
        )
        medicion = verdadera + ruido
        medicion[2] = float(normalizar_angulo(medicion[2]))
        mediciones.append(medicion)

    return np.asarray(mediciones, dtype=float)
```

#### Integración de la odometría

Integra una secuencia de odometrías para obtener una trayectoria inicial.

```python
def integrar_odometria(mediciones, pose_inicial=None):
    """Integra una secuencia de odometrías para obtener una trayectoria inicial."""

    mediciones = np.asarray(mediciones, dtype=float)
    if mediciones.ndim != 2 or mediciones.shape[1] != 3:
        raise ValueError("Las odometrías deben tener forma (N-1, 3).")
    pose = np.zeros(3, dtype=float) if pose_inicial is None else validar_pose(pose_inicial)
    trayectoria = [pose.copy()]
    for medicion in mediciones:
        pose = componer_poses_se2(pose, medicion)
        trayectoria.append(pose.copy())
    return validar_trayectoria(np.asarray(trayectoria, dtype=float))
```

### 6.8.45.3. Lugares comunes, alineación y RANSAC


La apariencia genera cuatro candidatos. La geometría rígida y RANSAC conservan los tres encuentros correctos y rechazan el alias perceptual.

#### Creación de lugares compartidos

Crea tres correspondencias correctas y un alias perceptual falso.

```python
def crear_lugares_compartidos(trayectoria_a_local, trayectoria_b_local):
    """Crea tres correspondencias correctas y un alias perceptual falso."""

    trayectoria_a_local = validar_trayectoria(trayectoria_a_local)
    trayectoria_b_local = validar_trayectoria(trayectoria_b_local)

    especificaciones = [
        ("c0", 2, 2, True, 0.13),
        ("c1", 5, 5, True, 0.16),
        ("c2", 8, 8, True, 0.18),
        ("c3", 1, 7, False, 0.11),
    ]

    lugares = []
    for nombre, indice_a, indice_b, correcto, distancia_descriptor in especificaciones:
        ruido_a = np.array(
            [0.025 * np.sin(indice_a + 0.4), 0.020 * np.cos(indice_a + 0.2)]
        )
        ruido_b = np.array(
            [0.022 * np.cos(indice_b + 0.3), -0.018 * np.sin(indice_b + 0.5)]
        )
        lugares.append(
            {
                "name": nombre,
                "pose_a": f"A_x{indice_a}",
                "pose_b": f"B_x{indice_b}",
                "index_a": indice_a,
                "index_b": indice_b,
                "point_a": trayectoria_a_local[indice_a, :2] + ruido_a,
                "point_b": trayectoria_b_local[indice_b, :2] + ruido_b,
                "descriptor_distance": float(distancia_descriptor),
                "is_true": bool(correcto),
            }
        )
    return lugares
```

#### Estimación rígida 2D mediante SVD

Estima la transformación que alinea puntos de B con puntos de A mediante SVD.

```python
def estimar_transformacion_rigida_2d(puntos_b, puntos_a):
    """Estima la transformación que alinea puntos de B con puntos de A mediante SVD."""

    puntos_b = np.asarray(puntos_b, dtype=float)
    puntos_a = np.asarray(puntos_a, dtype=float)
    if puntos_b.shape != puntos_a.shape or puntos_b.ndim != 2 or puntos_b.shape[1] != 2:
        raise ValueError("Los conjuntos de puntos deben tener la misma forma (N, 2).")
    if len(puntos_a) < 2:
        raise ValueError("Se necesitan al menos dos correspondencias.")

    centro_b = np.mean(puntos_b, axis=0)
    centro_a = np.mean(puntos_a, axis=0)
    qb = puntos_b - centro_b
    qa = puntos_a - centro_a
    h = qb.T @ qa
    u, _, vt = np.linalg.svd(h)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1, :] *= -1.0
        rotacion = vt.T @ u.T
    traslacion = centro_a - rotacion @ centro_b
    angulo = atan2(rotacion[1, 0], rotacion[0, 0])
    return validar_pose([traslacion[0], traslacion[1], angulo])
```

#### Aplicación de la transformación a puntos

Aplica una transformación SE(2) a un conjunto de puntos 2D.

```python
def aplicar_transformacion_puntos(puntos, transformacion):
    """Aplica una transformación SE(2) a un conjunto de puntos 2D."""

    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    transformacion = validar_pose(transformacion)
    return (rotacion_2d(transformacion[2]) @ puntos.T).T + transformacion[:2]
```

#### Verificación inter-robot mediante RANSAC

Verifica correspondencias inter-robot probando todas las muestras mínimas.

```python
def verificar_transformacion_ransac(lugares, umbral=UMBRAL_RANSAC):
    """Verifica correspondencias inter-robot probando todas las muestras mínimas."""

    if len(lugares) < 2:
        raise ValueError("RANSAC necesita al menos dos correspondencias.")

    puntos_a = np.vstack([lugar["point_a"] for lugar in lugares])
    puntos_b = np.vstack([lugar["point_b"] for lugar in lugares])
    historial = []
    mejor = None

    for indice_hipotesis, muestra in enumerate(combinations(range(len(lugares)), 2)):
        transformacion = estimar_transformacion_rigida_2d(
            puntos_b[list(muestra)], puntos_a[list(muestra)]
        )
        transformados = aplicar_transformacion_puntos(puntos_b, transformacion)
        errores = np.linalg.norm(transformados - puntos_a, axis=1)
        inliers = errores <= float(umbral)
        numero_inliers = int(np.sum(inliers))
        rmse = (
            float(np.sqrt(np.mean(errores[inliers] ** 2)))
            if numero_inliers > 0
            else float("inf")
        )
        entrada = {
            "hypothesis": indice_hipotesis,
            "sample": tuple(int(v) for v in muestra),
            "transform": transformacion,
            "errors": errores,
            "inliers": inliers,
            "inlier_count": numero_inliers,
            "rmse": rmse,
        }
        historial.append(entrada)
        criterio = (-numero_inliers, rmse, muestra)
        if mejor is None or criterio < mejor[0]:
            mejor = (criterio, entrada)

    mejor_entrada = mejor[1]
    inliers_iniciales = mejor_entrada["inliers"]
    if int(np.sum(inliers_iniciales)) >= 2:
        refinada = estimar_transformacion_rigida_2d(
            puntos_b[inliers_iniciales], puntos_a[inliers_iniciales]
        )
    else:
        refinada = mejor_entrada["transform"]

    transformados = aplicar_transformacion_puntos(puntos_b, refinada)
    errores = np.linalg.norm(transformados - puntos_a, axis=1)
    inliers = errores <= float(umbral)
    numero_inliers = int(np.sum(inliers))
    rmse = (
        float(np.sqrt(np.mean(errores[inliers] ** 2)))
        if numero_inliers > 0
        else float("inf")
    )

    return {
        "transform": refinada,
        "errors": errores,
        "inliers": inliers,
        "outliers": ~inliers,
        "inlier_count": numero_inliers,
        "outlier_count": int(len(lugares) - numero_inliers),
        "inlier_ratio": float(numero_inliers / len(lugares)),
        "rmse": rmse,
        "accepted": bool(numero_inliers >= MIN_INLIERS_RANSAC),
        "history": historial,
        "threshold": float(umbral),
    }
```

#### Creación de restricciones inter-robot válidas

Crea mediciones pose-pose para los lugares verificados como inliers.

```python
def crear_mediciones_inter_robot(trayectoria_a_global, trayectoria_b_global, lugares, ransac):
    """Crea mediciones pose-pose para los lugares verificados como inliers."""

    trayectoria_a_global = validar_trayectoria(trayectoria_a_global)
    trayectoria_b_global = validar_trayectoria(trayectoria_b_global)
    mediciones = []

    for indice, lugar in enumerate(lugares):
        if not bool(ransac["inliers"][indice]):
            continue
        ia = lugar["index_a"]
        ib = lugar["index_b"]
        verdadera = calcular_movimiento_relativo(
            trayectoria_a_global[ia], trayectoria_b_global[ib]
        )
        ruido = np.array(
            [
                0.018 * np.cos(indice + 0.4),
                0.014 * np.sin(indice + 0.8),
                np.deg2rad(0.28 * np.cos(indice + 0.2)),
            ],
            dtype=float,
        )
        medicion = verdadera + ruido
        medicion[2] = float(normalizar_angulo(medicion[2]))
        mediciones.append(
            {
                "factor_name": f"inter_{lugar['name']}",
                "node_i": lugar["pose_a"],
                "node_j": lugar["pose_b"],
                "measurement": medicion,
                "is_false": False,
                "candidate_name": lugar["name"],
            }
        )

    return mediciones
```

#### Creación de una restricción falsa

Construye la falsa restricción que habría producido el alias rechazado.

```python
def crear_medicion_inter_robot_falsa(trayectoria_a_global, trayectoria_b_global, lugar_falso):
    """Construye la falsa restricción que habría producido el alias rechazado."""

    ia = lugar_falso["index_a"]
    ib = lugar_falso["index_b"]
    # La medición falsa imita una coincidencia de lugar: traslación casi nula.
    medicion = np.array([0.10, -0.08, np.deg2rad(3.0)], dtype=float)
    verdadera = calcular_movimiento_relativo(
        trayectoria_a_global[ia], trayectoria_b_global[ib]
    )
    return {
        "factor_name": "inter_falsa_c3",
        "node_i": lugar_falso["pose_a"],
        "node_j": lugar_falso["pose_b"],
        "measurement": medicion,
        "true_relative": verdadera,
        "is_false": True,
        "candidate_name": lugar_falso["name"],
    }
```

### 6.8.45.4. Creación de los grafos locales y del grafo global


Cada pose utiliza un identificador que incluye el robot:

```text
A_x0, A_x1, ...

B_x0, B_x1, ...
```

Los grafos locales se fusionan y las restricciones inter-robot convierten las dos componentes en una sola.

#### Creación de los grafos locales

Crea los dos pose graphs locales antes de la fusión.

```python
def crear_grafos_locales(trayectoria_a_inicial, trayectoria_b_inicial, odometria_a, odometria_b):
    """Crea los dos pose graphs locales antes de la fusión."""

    grafo_a = nx.Graph(robot="A", frame="W_A")
    grafo_b = nx.Graph(robot="B", frame="W_B")

    for indice, pose in enumerate(validar_trayectoria(trayectoria_a_inicial)):
        grafo_a.add_node(f"A_x{indice}", estimate=pose.copy(), robot="A", index=indice)
    for indice, pose in enumerate(validar_trayectoria(trayectoria_b_inicial)):
        grafo_b.add_node(f"B_x{indice}", estimate=pose.copy(), robot="B", index=indice)

    for indice, medicion in enumerate(np.asarray(odometria_a, dtype=float)):
        grafo_a.add_edge(
            f"A_x{indice}", f"A_x{indice + 1}",
            measurement=medicion.copy(), factor_type="odometry"
        )
    for indice, medicion in enumerate(np.asarray(odometria_b, dtype=float)):
        grafo_b.add_edge(
            f"B_x{indice}", f"B_x{indice + 1}",
            measurement=medicion.copy(), factor_type="odometry"
        )

    return grafo_a, grafo_b
```

#### Fusión en un grafo global

Fusiona ambos pose graphs y añade las restricciones inter-robot aceptadas.

```python
def crear_grafo_global(trayectoria_a_inicial, trayectoria_b_alineada, odometria_a, odometria_b, mediciones_inter):
    """Fusiona ambos pose graphs y añade las restricciones inter-robot aceptadas."""

    grafo = nx.Graph(name="SLAM multi-robot")
    factores = {}
    orden_factores = []

    for robot, trayectoria in (("A", trayectoria_a_inicial), ("B", trayectoria_b_alineada)):
        for indice, pose in enumerate(validar_trayectoria(trayectoria)):
            nombre = f"{robot}_x{indice}"
            grafo.add_node(nombre, estimate=pose.copy(), robot=robot, index=indice)

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    prior = {
        "factor_name": "prior_A_x0",
        "factor_type": "prior",
        "variables": ("A_x0",),
        "measurement": np.zeros(3, dtype=float),
        "covariance": cov_prior,
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
        "is_inter_robot": False,
        "is_false": False,
    }
    factores[prior["factor_name"]] = prior
    orden_factores.append(prior["factor_name"])

    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)
    info_odom = calcular_matriz_informacion(cov_odom)
    for robot, odometria in (("A", odometria_a), ("B", odometria_b)):
        for indice, medicion in enumerate(np.asarray(odometria, dtype=float)):
            nombre = f"odom_{robot}_{indice}_{indice + 1}"
            factor = {
                "factor_name": nombre,
                "factor_type": "odometry",
                "variables": (f"{robot}_x{indice}", f"{robot}_x{indice + 1}"),
                "measurement": medicion.copy(),
                "covariance": cov_odom.copy(),
                "information": info_odom.copy(),
                "robust_kernel": None,
                "is_inter_robot": False,
                "is_false": False,
            }
            factores[nombre] = factor
            orden_factores.append(nombre)
            grafo.add_edge(*factor["variables"], factor_name=nombre, factor_type="odometry")

    cov_inter = crear_covarianza_diagonal(SIGMAS_INTER_ROBOT)
    info_inter = calcular_matriz_informacion(cov_inter)
    for especificacion in mediciones_inter:
        nombre = especificacion["factor_name"]
        factor = {
            "factor_name": nombre,
            "factor_type": "inter_robot",
            "variables": (especificacion["node_i"], especificacion["node_j"]),
            "measurement": especificacion["measurement"].copy(),
            "covariance": cov_inter.copy(),
            "information": info_inter.copy(),
            "robust_kernel": {"type": "huber", "delta": DELTA_HUBER},
            "is_inter_robot": True,
            "is_false": False,
            "candidate_name": especificacion["candidate_name"],
        }
        factores[nombre] = factor
        orden_factores.append(nombre)
        grafo.add_edge(*factor["variables"], factor_name=nombre, factor_type="inter_robot")

    grafo.graph["factors"] = factores
    grafo.graph["factor_order"] = orden_factores
    grafo.graph["node_order"] = [
        *(f"A_x{i}" for i in range(NUM_POSES_A)),
        *(f"B_x{i}" for i in range(NUM_POSES_B)),
    ]
    grafo.graph["state_dimension"] = 3 * (NUM_POSES_A + NUM_POSES_B)
    return grafo
```

#### Extracción del estado global

Extrae las poses del grafo en el orden global de nodos.

```python
def obtener_estimaciones(grafo):
    """Extrae las poses del grafo en el orden global de nodos."""

    return np.vstack(
        [grafo.nodes[nombre]["estimate"] for nombre in grafo.graph["node_order"]]
    )
```

#### Actualización de las estimaciones

Actualiza las estimaciones almacenadas en los nodos.

```python
def actualizar_estimaciones_grafo(grafo, estimaciones):
    """Actualiza las estimaciones almacenadas en los nodos."""

    estimaciones = validar_trayectoria(
        estimaciones, len(grafo.graph["node_order"]), "estimaciones"
    )
    for nombre, pose in zip(grafo.graph["node_order"], estimaciones):
        grafo.nodes[nombre]["estimate"] = pose.copy()
```

### 6.8.45.5. Residuos, robustez y sistema lineal global


El sistema conjunto utiliza:

```math
H
=
J^T\Omega_{\mathrm{ef}}J
```

```math
g
=
J^T\Omega_{\mathrm{ef}}e
```

Para los factores inter-robot:

```math
\Omega_{\mathrm{ef}}
=
w\Omega
```

#### Residuo del prior

Calcula el residuo de un prior absoluto.

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el residuo de un prior absoluto."""

    residuo = validar_pose(pose) - validar_pose(medicion)
    residuo[2] = float(normalizar_angulo(residuo[2]))
    return residuo
```

#### Residuo pose-pose

Calcula el residuo de un factor pose-pose.

```python
def calcular_residuo_relativo(pose_i, pose_j, medicion):
    """Calcula el residuo de un factor pose-pose."""

    prediccion = calcular_movimiento_relativo(pose_i, pose_j)
    residuo = prediccion - validar_pose(medicion)
    residuo[2] = float(normalizar_angulo(residuo[2]))
    return residuo
```

#### Residuo de cualquier factor

Evalúa el residuo de cualquier factor del grafo multi-robot.

```python
def calcular_residuo_factor(factor, poses):
    """Evalúa el residuo de cualquier factor del grafo multi-robot."""

    if factor["factor_type"] == "prior":
        return calcular_residuo_prior(poses[factor["variables"][0]], factor["measurement"])
    i, j = factor["variables"]
    return calcular_residuo_relativo(poses[i], poses[j], factor["measurement"])
```

#### Jacobianos numéricos de un factor

Calcula jacobianos centrales respecto a las poses del factor.

```python
def calcular_jacobianos_numericos_factor(factor, poses, epsilon=EPSILON_JACOBIANO):
    """Calcula jacobianos centrales respecto a las poses del factor."""

    jacobianos = {}
    for nombre in factor["variables"]:
        jacobiano = np.zeros((3, 3), dtype=float)
        for columna in range(3):
            incremento = np.zeros(3, dtype=float)
            incremento[columna] = epsilon
            poses_mas = {clave: valor.copy() for clave, valor in poses.items()}
            poses_menos = {clave: valor.copy() for clave, valor in poses.items()}
            poses_mas[nombre] = aplicar_incremento_local(poses_mas[nombre], incremento)
            poses_menos[nombre] = aplicar_incremento_local(poses_menos[nombre], -incremento)
            r_mas = calcular_residuo_factor(factor, poses_mas)
            r_menos = calcular_residuo_factor(factor, poses_menos)
            diferencia = r_mas - r_menos
            diferencia[2] = float(normalizar_angulo(diferencia[2]))
            jacobiano[:, columna] = diferencia / (2.0 * epsilon)
        jacobianos[nombre] = jacobiano
    return jacobianos
```

#### Norma de Mahalanobis

Calcula la norma de Mahalanobis de un residuo.

```python
def calcular_norma_mahalanobis(residuo, informacion):
    """Calcula la norma de Mahalanobis de un residuo."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    valor = float(residuo.T @ informacion @ residuo)
    return float(np.sqrt(max(valor, 0.0)))
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber.

```python
def calcular_peso_huber(norma, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber."""

    norma = float(abs(norma))
    if norma <= float(delta) or norma <= 1e-15:
        return 1.0
    return float(delta / norma)
```

#### Coste de Huber

Calcula la pérdida de Huber para una norma no negativa.

```python
def calcular_coste_huber(norma, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber para una norma no negativa."""

    norma = float(abs(norma))
    delta = float(delta)
    if norma <= delta:
        return 0.5 * norma**2
    return delta * (norma - 0.5 * delta)
```

#### Ensamblaje del sistema multi-robot

Ensambla residuo, Jacobiano, Hessiana, gradiente y costes del grafo.

```python
def ensamblar_sistema_global(grafo, estimaciones, robusto=True):
    """Ensambla residuo, Jacobiano, Hessiana, gradiente y costes del grafo."""

    estimaciones = validar_trayectoria(
        estimaciones, len(grafo.graph["node_order"]), "estimaciones"
    )
    nombres = grafo.graph["node_order"]
    indices = {nombre: 3 * indice for indice, nombre in enumerate(nombres)}
    poses = {nombre: estimaciones[indice].copy() for indice, nombre in enumerate(nombres)}
    filas = 3 * len(grafo.graph["factor_order"])
    columnas = 3 * len(nombres)
    residuo_global = np.zeros(filas, dtype=float)
    jacobiano_global = np.zeros((filas, columnas), dtype=float)
    informacion_global = np.zeros((filas, filas), dtype=float)
    pesos = {}
    mahalanobis = {}
    coste_por_tipo = {"prior": 0.0, "odometry": 0.0, "inter_robot": 0.0}
    coste_total = 0.0

    for indice_factor, nombre_factor in enumerate(grafo.graph["factor_order"]):
        factor = grafo.graph["factors"][nombre_factor]
        residuo = calcular_residuo_factor(factor, poses)
        jacobianos = calcular_jacobianos_numericos_factor(factor, poses)
        norma = calcular_norma_mahalanobis(residuo, factor["information"])
        kernel = factor.get("robust_kernel")
        peso = 1.0
        if robusto and kernel is not None and kernel.get("type") == "huber":
            peso = calcular_peso_huber(norma, kernel.get("delta", DELTA_HUBER))
            coste_factor = calcular_coste_huber(norma, kernel.get("delta", DELTA_HUBER))
        else:
            coste_factor = 0.5 * norma**2

        fila = slice(3 * indice_factor, 3 * indice_factor + 3)
        residuo_global[fila] = residuo
        informacion_global[fila, fila] = peso * factor["information"]
        for nombre_variable, jacobiano in jacobianos.items():
            columna = slice(indices[nombre_variable], indices[nombre_variable] + 3)
            jacobiano_global[fila, columna] = jacobiano

        pesos[nombre_factor] = float(peso)
        mahalanobis[nombre_factor] = float(norma)
        coste_por_tipo[factor["factor_type"]] += float(coste_factor)
        coste_total += float(coste_factor)

    hessiana = jacobiano_global.T @ informacion_global @ jacobiano_global
    gradiente = jacobiano_global.T @ informacion_global @ residuo_global

    return {
        "residual": residuo_global,
        "jacobian": jacobiano_global,
        "information": informacion_global,
        "hessian": hessiana,
        "gradient": gradiente,
        "weights": pesos,
        "mahalanobis": mahalanobis,
        "cost": float(coste_total),
        "cost_by_type": coste_por_tipo,
    }
```

#### Actualización del estado conjunto

Aplica un vector de incrementos locales a todas las poses.

```python
def aplicar_incremento_global(estimaciones, incremento):
    """Aplica un vector de incrementos locales a todas las poses."""

    estimaciones = validar_trayectoria(estimaciones)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3 * len(estimaciones),):
        raise ValueError("El incremento global tiene una dimensión incorrecta.")
    actualizadas = []
    for indice, pose in enumerate(estimaciones):
        actualizadas.append(
            aplicar_incremento_local(pose, incremento[3 * indice:3 * indice + 3])
        )
    return validar_trayectoria(np.asarray(actualizadas, dtype=float))
```

### 6.8.45.6. Métricas, optimización y resultado completo


La transformación inicial coloca aproximadamente el mapa B en el marco de A.

La optimización posterior corrige las poses de ambos robots y distribuye los errores entre odometría y restricciones inter-robot.

#### Métricas de las dos trayectorias

Calcula RMSE global y métricas separadas para ambos robots.

```python
def calcular_metricas_multi_robot(estimaciones, trayectoria_a_real, trayectoria_b_real):
    """Calcula RMSE global y métricas separadas para ambos robots."""

    estimaciones = validar_trayectoria(
        estimaciones, NUM_POSES_A + NUM_POSES_B, "estimaciones"
    )
    real = np.vstack(
        [validar_trayectoria(trayectoria_a_real), validar_trayectoria(trayectoria_b_real)]
    )
    error_posicion = np.linalg.norm(estimaciones[:, :2] - real[:, :2], axis=1)
    error_angular = normalizar_angulo(estimaciones[:, 2] - real[:, 2])
    error_a = error_posicion[:NUM_POSES_A]
    error_b = error_posicion[NUM_POSES_A:]
    ang_a = error_angular[:NUM_POSES_A]
    ang_b = error_angular[NUM_POSES_A:]
    return {
        "position_rmse": float(np.sqrt(np.mean(error_posicion**2))),
        "position_rmse_a": float(np.sqrt(np.mean(error_a**2))),
        "position_rmse_b": float(np.sqrt(np.mean(error_b**2))),
        "position_max": float(np.max(error_posicion)),
        "orientation_rmse_deg": float(np.rad2deg(np.sqrt(np.mean(error_angular**2)))),
        "orientation_rmse_a_deg": float(np.rad2deg(np.sqrt(np.mean(ang_a**2)))),
        "orientation_rmse_b_deg": float(np.rad2deg(np.sqrt(np.mean(ang_b**2)))),
    }
```

#### Error de la transformación entre mapas

Compara una transformación estimada con la transformación real.

```python
def calcular_error_transformacion(transformacion_estimada, transformacion_real):
    """Compara una transformación estimada con la transformación real."""

    error = calcular_movimiento_relativo(transformacion_real, transformacion_estimada)
    return {
        "translation": float(np.linalg.norm(error[:2])),
        "angle_deg": float(abs(np.rad2deg(normalizar_angulo(error[2])))),
        "relative_error": error,
    }
```

#### Optimización conjunta con Levenberg-Marquardt

Optimiza el pose graph global mediante Levenberg-Marquardt robusto.

```python
def optimizar_grafo_multi_robot(grafo, estimaciones_iniciales, trayectoria_a_real, trayectoria_b_real):
    """Optimiza el pose graph global mediante Levenberg-Marquardt robusto."""

    estimaciones = validar_trayectoria(
        estimaciones_iniciales, NUM_POSES_A + NUM_POSES_B, "estimaciones iniciales"
    )
    damping = DAMPING_INICIAL
    historial = []
    convergio = False

    for iteracion in range(MAX_ITERACIONES_LM):
        sistema_antes = ensamblar_sistema_global(grafo, estimaciones, robusto=True)
        h = sistema_antes["hessian"]
        g = sistema_antes["gradient"]
        diagonal = np.maximum(np.diag(h), 1e-9)
        aceptado = False
        estimaciones_candidatas = estimaciones.copy()
        sistema_despues = sistema_antes
        incremento = np.zeros(3 * len(estimaciones), dtype=float)

        for _ in range(12):
            h_lm = h + damping * np.diag(diagonal)
            try:
                incremento = np.linalg.solve(h_lm, -g)
            except np.linalg.LinAlgError:
                incremento = np.linalg.lstsq(h_lm, -g, rcond=None)[0]
            estimaciones_candidatas = aplicar_incremento_global(estimaciones, incremento)
            sistema_despues = ensamblar_sistema_global(
                grafo, estimaciones_candidatas, robusto=True
            )
            if sistema_despues["cost"] < sistema_antes["cost"]:
                aceptado = True
                break
            damping *= 8.0

        metricas_antes = calcular_metricas_multi_robot(
            estimaciones, trayectoria_a_real, trayectoria_b_real
        )
        metricas_despues = calcular_metricas_multi_robot(
            estimaciones_candidatas, trayectoria_a_real, trayectoria_b_real
        )
        transformacion_b_antes = estimaciones[NUM_POSES_A]
        transformacion_b_despues = estimaciones_candidatas[NUM_POSES_A]

        historial.append(
            {
                "iteration": iteracion,
                "accepted": aceptado,
                "cost_before": sistema_antes["cost"],
                "cost_after": sistema_despues["cost"],
                "damping_before": damping,
                "damping_after": damping * 0.35 if aceptado else damping,
                "step_norm": float(np.linalg.norm(incremento)),
                "estimates_before": estimaciones.copy(),
                "estimates_after": estimaciones_candidatas.copy(),
                "metrics_before": metricas_antes,
                "metrics_after": metricas_despues,
                "transform_b_before": transformacion_b_antes.copy(),
                "transform_b_after": transformacion_b_despues.copy(),
                "weights_after": dict(sistema_despues["weights"]),
                "mahalanobis_after": dict(sistema_despues["mahalanobis"]),
            }
        )

        if not aceptado:
            break

        estimaciones = estimaciones_candidatas
        damping = max(damping * 0.35, 1e-9)
        if np.linalg.norm(incremento) < TOLERANCIA_PASO:
            convergio = True
            break

    sistema_final = ensamblar_sistema_global(grafo, estimaciones, robusto=True)
    if historial and historial[-1]["accepted"]:
        convergio = convergio or historial[-1]["step_norm"] < 1e-6

    return {
        "estimates": estimaciones,
        "history": historial,
        "iterations": len(historial),
        "converged": bool(convergio),
        "final_system": sistema_final,
    }
```

#### Análisis de la restricción inter-robot falsa

Evalúa el outlier que habría creado el alias perceptual rechazado.

```python
def analizar_restriccion_falsa(grafo, estimaciones, especificacion_falsa):
    """Evalúa el outlier que habría creado el alias perceptual rechazado."""

    cov = crear_covarianza_diagonal(SIGMAS_INTER_ROBOT_FALSA)
    factor = {
        "factor_name": especificacion_falsa["factor_name"],
        "factor_type": "inter_robot",
        "variables": (especificacion_falsa["node_i"], especificacion_falsa["node_j"]),
        "measurement": especificacion_falsa["measurement"],
        "covariance": cov,
        "information": calcular_matriz_informacion(cov),
        "robust_kernel": {"type": "huber", "delta": DELTA_HUBER},
        "is_inter_robot": True,
        "is_false": True,
    }
    poses = {
        nombre: estimaciones[indice].copy()
        for indice, nombre in enumerate(grafo.graph["node_order"])
    }
    residuo = calcular_residuo_factor(factor, poses)
    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    return {
        "factor": factor,
        "residual": residuo,
        "mahalanobis": norma,
        "huber_weight": calcular_peso_huber(norma, DELTA_HUBER),
        "quadratic_cost": 0.5 * norma**2,
        "robust_cost": calcular_coste_huber(norma, DELTA_HUBER),
    }
```

#### Construcción del resultado completo

Construye el escenario, verifica encuentros, fusiona grafos y optimiza.

```python
def crear_resultado_multi_robot_slam():
    """Construye el escenario, verifica encuentros, fusiona grafos y optimiza."""

    trayectoria_a_global, trayectoria_b_global = crear_trayectorias_globales_reales()
    locales = expresar_trayectorias_en_marcos_locales(
        trayectoria_a_global, trayectoria_b_global
    )
    trayectoria_a_local_real = locales["trajectory_a_local"]
    trayectoria_b_local_real = locales["trajectory_b_local"]
    transformacion_real = locales["transform_a_b_true"]

    odometria_a = crear_mediciones_odometria(trayectoria_a_local_real, "A")
    odometria_b = crear_mediciones_odometria(trayectoria_b_local_real, "B")
    trayectoria_a_local_inicial = integrar_odometria(odometria_a)
    trayectoria_b_local_inicial = integrar_odometria(odometria_b)

    grafo_a, grafo_b = crear_grafos_locales(
        trayectoria_a_local_inicial,
        trayectoria_b_local_inicial,
        odometria_a,
        odometria_b,
    )

    lugares = crear_lugares_compartidos(
        trayectoria_a_local_inicial, trayectoria_b_local_inicial
    )
    ransac = verificar_transformacion_ransac(lugares)
    transformacion_inicial = ransac["transform"]
    trayectoria_b_alineada_inicial = transformar_trayectoria(
        trayectoria_b_local_inicial, transformacion_inicial
    )
    trayectoria_a_global_inicial = transformar_trayectoria(
        trayectoria_a_local_inicial, locales["transform_global_a"]
    )

    mediciones_inter = crear_mediciones_inter_robot(
        trayectoria_a_global, trayectoria_b_global, lugares, ransac
    )
    lugar_falso = next(lugar for lugar in lugares if not lugar["is_true"])
    medicion_falsa = crear_medicion_inter_robot_falsa(
        trayectoria_a_global, trayectoria_b_global, lugar_falso
    )

    grafo_global = crear_grafo_global(
        trayectoria_a_global_inicial,
        trayectoria_b_alineada_inicial,
        odometria_a,
        odometria_b,
        mediciones_inter,
    )
    estimaciones_iniciales = obtener_estimaciones(grafo_global)
    metricas_iniciales = calcular_metricas_multi_robot(
        estimaciones_iniciales, trayectoria_a_global, trayectoria_b_global
    )
    error_transformacion_inicial = calcular_error_transformacion(
        transformacion_inicial, transformacion_real
    )

    optimizacion = optimizar_grafo_multi_robot(
        grafo_global,
        estimaciones_iniciales,
        trayectoria_a_global,
        trayectoria_b_global,
    )
    estimaciones_finales = optimizacion["estimates"]
    actualizar_estimaciones_grafo(grafo_global, estimaciones_finales)
    trayectoria_a_final = estimaciones_finales[:NUM_POSES_A]
    trayectoria_b_final = estimaciones_finales[NUM_POSES_A:]
    transformacion_final = trayectoria_b_final[0]
    metricas_finales = calcular_metricas_multi_robot(
        estimaciones_finales, trayectoria_a_global, trayectoria_b_global
    )
    error_transformacion_final = calcular_error_transformacion(
        transformacion_final, transformacion_real
    )
    falsa = analizar_restriccion_falsa(
        grafo_global, estimaciones_finales, medicion_falsa
    )

    grafo_separado = nx.disjoint_union(grafo_a, grafo_b)
    componentes_antes = nx.number_connected_components(grafo_separado)
    componentes_despues = nx.number_connected_components(grafo_global)

    return {
        "true_trajectory_a_global": trayectoria_a_global,
        "true_trajectory_b_global": trayectoria_b_global,
        "true_trajectory_a_local": trayectoria_a_local_real,
        "true_trajectory_b_local": trayectoria_b_local_real,
        "initial_trajectory_a_local": trayectoria_a_local_inicial,
        "initial_trajectory_b_local": trayectoria_b_local_inicial,
        "initial_trajectory_a_global": trayectoria_a_global_inicial,
        "initial_trajectory_b_aligned": trayectoria_b_alineada_inicial,
        "optimized_trajectory_a": trayectoria_a_final,
        "optimized_trajectory_b": trayectoria_b_final,
        "transform_a_b_true": transformacion_real,
        "transform_a_b_initial": transformacion_inicial,
        "transform_a_b_final": transformacion_final,
        "transform_error_initial": error_transformacion_inicial,
        "transform_error_final": error_transformacion_final,
        "odometry_a": odometria_a,
        "odometry_b": odometria_b,
        "local_graph_a": grafo_a,
        "local_graph_b": grafo_b,
        "global_graph": grafo_global,
        "shared_places": lugares,
        "ransac": ransac,
        "inter_robot_measurements": mediciones_inter,
        "false_inter_robot_measurement": medicion_falsa,
        "false_constraint_analysis": falsa,
        "initial_estimates": estimaciones_iniciales,
        "optimized_estimates": estimaciones_finales,
        "initial_metrics": metricas_iniciales,
        "final_metrics": metricas_finales,
        "optimization": optimizacion,
        "components_before": componentes_antes,
        "components_after": componentes_despues,
        "parameters": {
            "ransac_threshold": UMBRAL_RANSAC,
            "min_ransac_inliers": MIN_INLIERS_RANSAC,
            "huber_delta": DELTA_HUBER,
            "sigmas_prior": SIGMAS_PRIOR.copy(),
            "sigmas_odometry": SIGMAS_ODOMETRIA.copy(),
            "sigmas_inter_robot": SIGMAS_INTER_ROBOT.copy(),
        },
    }
```

### 6.8.45.7. Validaciones finales


Las validaciones comprueban transformaciones, RANSAC, conectividad, dimensiones del sistema, convergencia y rechazo del candidato falso.

#### Validación de transformaciones

Valida marcos locales, transformación real y alineación estimada.

```python
def validar_transformaciones(resultado):
    """Valida marcos locales, transformación real y alineación estimada."""

    identidad = componer_poses_se2(
        resultado["transform_a_b_true"], invertir_pose_se2(resultado["transform_a_b_true"])
    )
    if not np.allclose(identidad, np.zeros(3), atol=1e-9):
        raise AssertionError("La transformación y su inversa no producen identidad.")
    b_recuperada = transformar_trayectoria(
        resultado["true_trajectory_b_local"], resultado["transform_a_b_true"]
    )
    if not np.allclose(b_recuperada, resultado["true_trajectory_b_global"], atol=1e-9):
        raise AssertionError("La transformación real no recupera el mapa global B.")
    if resultado["transform_error_initial"]["translation"] >= 0.50:
        raise AssertionError("La alineación inicial es demasiado imprecisa.")
```

#### Validación de RANSAC

Valida que RANSAC acepte las tres correspondencias correctas y rechace el alias.

```python
def validar_ransac(resultado):
    """Valida que RANSAC acepte las tres correspondencias correctas y rechace el alias."""

    ransac = resultado["ransac"]
    if ransac["inlier_count"] != 3 or ransac["outlier_count"] != 1:
        raise AssertionError("RANSAC debe producir tres inliers y un outlier.")
    for lugar, inlier in zip(resultado["shared_places"], ransac["inliers"]):
        if bool(inlier) != bool(lugar["is_true"]):
            raise AssertionError("La clasificación RANSAC no coincide con la verdad.")
    if not ransac["accepted"]:
        raise AssertionError("La transformación inter-robot debe aceptarse.")
```

#### Validación de los grafos

Valida identificadores, conectividad y factores del grafo global.

```python
def validar_grafos(resultado):
    """Valida identificadores, conectividad y factores del grafo global."""

    if resultado["components_before"] != 2:
        raise AssertionError("Antes de fusionar deben existir dos componentes.")
    if resultado["components_after"] != 1:
        raise AssertionError("Después de fusionar debe existir una componente.")
    grafo = resultado["global_graph"]
    if grafo.number_of_nodes() != NUM_POSES_A + NUM_POSES_B:
        raise AssertionError("Número incorrecto de nodos globales.")
    if len(grafo.graph["factor_order"]) != 1 + 18 + 3:
        raise AssertionError("Número incorrecto de factores globales.")
    if len(set(grafo.graph["node_order"])) != len(grafo.graph["node_order"]):
        raise AssertionError("Los identificadores globales deben ser únicos.")
    if not all(nombre.startswith(("A_x", "B_x")) for nombre in grafo.nodes):
        raise AssertionError("Cada pose debe conservar el prefijo de robot.")
```

#### Validación del sistema global

Valida dimensiones, simetría y valores finitos del sistema optimizado.

```python
def validar_sistema_global(resultado):
    """Valida dimensiones, simetría y valores finitos del sistema optimizado."""

    sistema = resultado["optimization"]["final_system"]
    dimension = 3 * (NUM_POSES_A + NUM_POSES_B)
    filas = 3 * (1 + 18 + 3)
    if sistema["jacobian"].shape != (filas, dimension):
        raise AssertionError("Forma incorrecta del Jacobiano global.")
    if sistema["hessian"].shape != (dimension, dimension):
        raise AssertionError("Forma incorrecta de la Hessiana global.")
    if not np.allclose(sistema["hessian"], sistema["hessian"].T, atol=1e-8):
        raise AssertionError("La Hessiana global debe ser simétrica.")
    for clave in ("residual", "jacobian", "information", "hessian", "gradient"):
        if not np.all(np.isfinite(sistema[clave])):
            raise AssertionError(f"El bloque {clave} contiene valores no finitos.")
```

#### Validación de la optimización

Valida convergencia y mejora de la fusión global.

```python
def validar_optimizacion(resultado):
    """Valida convergencia y mejora de la fusión global."""

    historial = resultado["optimization"]["history"]
    if not historial:
        raise AssertionError("La optimización debe registrar iteraciones.")
    if not all(entrada["cost_after"] <= entrada["cost_before"] + 1e-10 for entrada in historial if entrada["accepted"]):
        raise AssertionError("Cada paso aceptado debe reducir el coste.")
    if resultado["final_metrics"]["position_rmse"] >= resultado["initial_metrics"]["position_rmse"]:
        raise AssertionError("La optimización debe reducir el RMSE global.")
    if resultado["transform_error_final"]["translation"] >= resultado["transform_error_initial"]["translation"]:
        raise AssertionError("La transformación final debe mejorar la inicial.")
    if resultado["final_metrics"]["position_rmse"] >= 0.18:
        raise AssertionError("El RMSE final debe ser inferior a 0.18 m.")
```

#### Validación de la restricción falsa

Valida que el alias rechazado produciría un factor claramente atípico.

```python
def validar_restriccion_falsa(resultado):
    """Valida que el alias rechazado produciría un factor claramente atípico."""

    falsa = resultado["false_constraint_analysis"]
    if falsa["mahalanobis"] <= 20.0:
        raise AssertionError("La falsa restricción debe tener Mahalanobis elevado.")
    if falsa["huber_weight"] >= 0.15:
        raise AssertionError("Huber debería reducir fuertemente la falsa restricción.")
```

#### Validación y resumen final

Ejecuta todas las validaciones y devuelve un resumen numérico.

```python
def validar_resultados(resultado, estados):
    """Ejecuta todas las validaciones y devuelve un resumen numérico."""

    validar_transformaciones(resultado)
    validar_ransac(resultado)
    validar_grafos(resultado)
    validar_sistema_global(resultado)
    validar_optimizacion(resultado)
    validar_restriccion_falsa(resultado)
    if len(estados) < 70:
        raise AssertionError("La demostración debe contener al menos 70 estados.")

    return {
        "robot_count": 2,
        "pose_count_a": NUM_POSES_A,
        "pose_count_b": NUM_POSES_B,
        "local_factor_count_a": resultado["local_graph_a"].number_of_edges(),
        "local_factor_count_b": resultado["local_graph_b"].number_of_edges(),
        "inter_candidate_count": len(resultado["shared_places"]),
        "inter_accepted_count": len(resultado["inter_robot_measurements"]),
        "ransac_inliers": resultado["ransac"]["inlier_count"],
        "ransac_outliers": resultado["ransac"]["outlier_count"],
        "ransac_rmse": resultado["ransac"]["rmse"],
        "components_before": resultado["components_before"],
        "components_after": resultado["components_after"],
        "initial_transform_translation_error": resultado["transform_error_initial"]["translation"],
        "initial_transform_angle_error_deg": resultado["transform_error_initial"]["angle_deg"],
        "final_transform_translation_error": resultado["transform_error_final"]["translation"],
        "final_transform_angle_error_deg": resultado["transform_error_final"]["angle_deg"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "final_rmse": resultado["final_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_metrics"]["orientation_rmse_deg"],
        "initial_cost": resultado["optimization"]["history"][0]["cost_before"],
        "final_cost": resultado["optimization"]["final_system"]["cost"],
        "optimization_iterations": resultado["optimization"]["iterations"],
        "optimization_converged": resultado["optimization"]["converged"],
        "false_constraint_mahalanobis": resultado["false_constraint_analysis"]["mahalanobis"],
        "false_constraint_huber_weight": resultado["false_constraint_analysis"]["huber_weight"],
        "jacobian_shape": resultado["optimization"]["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["optimization"]["final_system"]["hessian"].shape,
        "state_count": len(estados),
    }
```

---

### Resultados calculados

#### Transformación entre los mapas

| Transformación | $x$ | $y$ | $\theta$ |
|---|---:|---:|---:|
| Real | `7.000000000 m` | `-1.000000000 m` | `168.000000000°` |
| Inicial mediante RANSAC | `7.091994056 m` | `-0.787864059 m` | `170.299539890°` |
| Final tras optimizar | `7.065058704 m` | `-0.818034469 m` | `169.779589922°` |

La transformación real es:

```math
T_{W_AW_B}^{\mathrm{real}}
=
\begin{bmatrix}
7.0\ \mathrm{m}\\
-1.0\ \mathrm{m}\\
168^\circ
\end{bmatrix}
```

La estimación inicial presenta:


```text
error de traslación:
0.231224055 m

error angular:
2.299539890°
```

Después de la optimización conjunta:


```text
error de traslación:
0.193246189 m

error angular:
1.779589922°
```

#### Lugares comunes

| Candidato | Pose de A | Pose de B | Punto en $W_A$ | Punto en $W_B$ | Distancia descriptor | Real |
|---|---|---|---|---|---:|:---:|
| `c0` | `A_x2` | `B_x2` | `(3.041210, 0.804217)` | `(4.244106, -0.935425)` | `0.130000` | `sí` |
| `c1` | `A_x5` | `B_x5` | `(4.377485, 4.676957)` | `(3.605827, -4.872957)` | `0.160000` | `sí` |
| `c2` | `A_x8` | `B_x8` | `(0.621108, 4.179483)` | `(7.223050, -3.813687)` | `0.180000` | `sí` |
| `c3` | `A_x1` | `B_x7` | `(1.486636, 0.187247)` | `(6.163406, -5.194652)` | `0.110000` | `no` |

El candidato falso `c3` tiene la menor distancia de descriptor:

```text
c3:
0.11
```

Por apariencia parece muy convincente.

Sin embargo, no es compatible con la transformación apoyada por los tres lugares reales.

#### Hipótesis de RANSAC

| Hipótesis | Muestra | Inliers | RMSE | Transformación estimada |
|---:|---|---:|---:|---|
| `0` | `0, 1` | `3` | `0.045704053 m` | `(7.080921859 m, -0.791009300 m, 170.170820735°)` |
| `1` | `0, 2` | `3` | `0.063350632 m` | `(7.045191218 m, -0.873606706 m, 169.656157789°)` |
| `2` | `0, 3` | `0` | `∞` | `(5.562791466 m, 5.554487579 m, -92.610499443°)` |
| `3` | `1, 2` | `3` | `0.071064640 m` | `(7.187484836 m, -0.690517809 m, 171.221860211°)` |
| `4` | `1, 3` | `0` | `∞` | `(9.582583164 m, 4.661276680 m, -115.607720300°)` |
| `5` | `2, 3` | `0` | `∞` | `(-6.709187139 m, -0.012485472 m, 49.732388976°)` |

#### Resultado de RANSAC

| Candidato | Error geométrico | Clasificación |
|---|---:|---|
| `c0` | `0.051544184 m` | `inlier` |
| `c1` | `0.057107598 m` | `inlier` |
| `c2` | `0.010881002 m` | `inlier` |
| `c3` | `5.199610926 m` | `outlier` |

```text
umbral:
0.550000 m

inliers:
3

outliers:
1

proporción de inliers:
0.750000000

RMSE de inliers:
0.044857095 m

hipótesis aceptada:
sí
```

Las tres correspondencias verdaderas son inliers.

El alias `c3` queda rechazado como outlier.

#### Restricciones inter-robot aceptadas

| Factor | Nodo A | Nodo B | Medición $\Delta x$ | Medición $\Delta y$ | Medición $\Delta\theta$ |
|---|---|---|---:|---:|---:|
| `inter_c0` | `A_x2` | `B_x2` | `0.016579098 m` | `0.010042985 m` | `120.274418642°` |
| `inter_c1` | `A_x5` | `B_x5` | `0.003059409 m` | `0.013633867 m` | `-31.898539829°` |
| `inter_c2` | `A_x8` | `B_x8` | `-0.013273087 m` | `0.004689834 m` | `17.835219687°` |

Estas tres restricciones conectan poses de robots distintos:

```text
A_x2 ↔ B_x2

A_x5 ↔ B_x5

A_x8 ↔ B_x8
```

#### Conectividad del grafo

| Fase | Componentes conexas |
|---|---:|
| Grafos locales separados | `2` |
| Grafo después de añadir factores inter-robot | `1` |

Antes de la fusión no existe ningún camino entre una pose de A y una pose de B.

Después de añadir la primera restricción inter-robot, el grafo completo queda conectado.

#### Estructura del sistema global

| Magnitud | Resultado |
|---|---:|
| Nodos | `20` |
| Aristas | `21` |
| Factores | `22` |
| Variables escalares | `60` |
| Filas del residuo | `66` |
| Forma del Jacobiano | `(66, 60)` |
| Forma de la Hessiana | `(60, 60)` |

Los 22 factores son:

```text
1 prior

9 odometrías de A

9 odometrías de B

3 restricciones inter-robot
```

#### Métricas antes y después de optimizar

| Métrica | Inicial | Final |
|---|---:|---:|
| RMSE global de posición | `0.076380542 m` | `0.065390685 m` |
| RMSE de posición de A | `0.050353036 m` | `0.038417910 m` |
| RMSE de posición de B | `0.095564356 m` | `0.084118652 m` |
| Error máximo de posición | `0.231224055 m` | `0.193246189 m` |
| RMSE angular global | `1.432035681 °` | `1.016328795 °` |
| RMSE angular de A | `1.525516306 °` | `0.960542761 °` |
| RMSE angular de B | `1.332010655 °` | `1.069208138 °` |

La optimización mejora tanto el error global como el error de cada robot.

La mejora es moderada porque la alineación inicial de RANSAC ya es razonable.

#### Historial de Levenberg-Marquardt

| Iteración | Coste antes | Coste después | Aceptada | RMSE después | RMSE angular | Error de marco | Error angular de marco | $\lambda$ | Norma del paso |
|---:|---:|---:|:---:|---:|---:|---:|---:|---:|---:|
| `1` | `0.600565650917` | `0.194397256976` | `sí` | `0.066886743 m` | `1.073555971°` | `0.198331347 m` | `1.843295687°` | `3.500000000000e-04` | `8.522344066598e-02` |
| `2` | `0.194397256976` | `0.194132422096` | `sí` | `0.065569656 m` | `1.023424917°` | `0.193866859 m` | `1.787070669°` | `1.225000000000e-04` | `1.507729307486e-02` |
| `3` | `0.194132422096` | `0.194128430668` | `sí` | `0.065400518 m` | `1.016705876°` | `0.193280101 m` | `1.779990676°` | `4.287500000000e-05` | `2.345235082126e-03` |
| `4` | `0.194128430668` | `0.194128418673` | `sí` | `0.065390882 m` | `1.016336288°` | `0.193246862 m` | `1.779597836°` | `1.500625000000e-05` | `1.350281100561e-04` |
| `5` | `0.194128418673` | `0.194128418668` | `sí` | `0.065390685 m` | `1.016328800°` | `0.193246189 m` | `1.779589926°` | `5.252187500000e-06` | `2.771526711848e-06` |
| `6` | `0.194128418668` | `0.194128418668` | `sí` | `0.065390685 m` | `1.016328795°` | `0.193246189 m` | `1.779589922°` | `7.529536000000e-03` | `1.988242227199e-09` |

```text
coste inicial:
0.600565650917

coste final:
0.194128418668

iteraciones:
6

convergencia:
sí
```

#### Peso de los factores finales

| Factor | Tipo | Mahalanobis | Peso |
|---|---|---:|---:|
| `prior_A_x0` | `prior` | `0.000000007` | `1.000000000000` |
| `odom_A_0_1` | `odometry` | `0.000000013` | `1.000000000000` |
| `odom_A_1_2` | `odometry` | `0.000000011` | `1.000000000000` |
| `odom_A_2_3` | `odometry` | `0.127679573` | `1.000000000000` |
| `odom_A_3_4` | `odometry` | `0.117752854` | `1.000000000000` |
| `odom_A_4_5` | `odometry` | `0.134416761` | `1.000000000000` |
| `odom_A_5_6` | `odometry` | `0.108725125` | `1.000000000000` |
| `odom_A_6_7` | `odometry` | `0.142289873` | `1.000000000000` |
| `odom_A_7_8` | `odometry` | `0.181661240` | `1.000000000000` |
| `odom_A_8_9` | `odometry` | `0.000000000` | `1.000000000000` |
| `odom_B_0_1` | `odometry` | `0.000000000` | `1.000000000000` |
| `odom_B_1_2` | `odometry` | `0.000000001` | `1.000000000000` |
| `odom_B_2_3` | `odometry` | `0.143143762` | `1.000000000000` |
| `odom_B_3_4` | `odometry` | `0.126548182` | `1.000000000000` |
| `odom_B_4_5` | `odometry` | `0.134958007` | `1.000000000000` |
| `odom_B_5_6` | `odometry` | `0.103310286` | `1.000000000000` |
| `odom_B_6_7` | `odometry` | `0.138844889` | `1.000000000000` |
| `odom_B_7_8` | `odometry` | `0.181293751` | `1.000000000000` |
| `odom_B_8_9` | `odometry` | `0.000000000` | `1.000000000000` |
| `inter_c0` | `inter_robot` | `0.256208550` | `1.000000000000` |
| `inter_c1` | `inter_robot` | `0.097447688` | `1.000000000000` |
| `inter_c2` | `inter_robot` | `0.286840266` | `1.000000000000` |

Las tres restricciones inter-robot aceptadas conservan peso uno.

Esto indica que son compatibles con la solución conjunta.

#### Restricción falsa hipotética

La restricción rechazada habría conectado:

```text
A_x1 ↔ B_x7
```

con una medición falsa:

```math
z_{\mathrm{falso}}
=
\begin{bmatrix}
0.10\ \mathrm{m}\\
-0.08\ \mathrm{m}\\
3^\circ
\end{bmatrix}
```

Su análisis es:

| Magnitud | Resultado |
|---|---:|
| Error residual en $x$ | `1.085673406` |
| Error residual en $y$ | `5.154175339` |
| Error residual angular | `178.379781574°` |
| Mahalanobis | `103.582129903` |
| Peso Huber hipotético | `0.024135437284` |
| Coste cuadrático | `5364.628817661` |
| Coste robusto | `255.830324758` |

El peso robusto sería pequeño:

```math
w_{\mathrm{falso}}
\approx
0.024135
```

Sin embargo, el código no añade esa arista al grafo.

La estrategia preferida es:

```text
descriptor:
propone el candidato

RANSAC:
rechaza la geometría falsa

kernel robusto:
actuaría solo como defensa adicional
```

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Robots | `2` |
| Poses de A | `10` |
| Poses de B | `10` |
| Factores locales de A | `9` |
| Factores locales de B | `9` |
| Candidatos inter-robot | `4` |
| Restricciones aceptadas | `3` |
| Inliers RANSAC | `3` |
| Outliers RANSAC | `1` |
| RMSE RANSAC | `0.044857095 m` |
| Componentes antes | `2` |
| Componentes después | `1` |
| Error inicial de traslación entre mapas | `0.231224055 m` |
| Error final de traslación entre mapas | `0.193246189 m` |
| Error angular inicial entre mapas | `2.299539890°` |
| Error angular final entre mapas | `1.779589922°` |
| RMSE global inicial | `0.076380542 m` |
| RMSE global final | `0.065390685 m` |
| RMSE angular inicial | `1.432035681°` |
| RMSE angular final | `1.016328795°` |
| Coste inicial | `0.600565650917` |
| Coste final | `0.194128418668` |
| Iteraciones | `6` |
| Convergencia | `sí` |
| Mahalanobis de la restricción falsa | `103.582129903` |
| Peso Huber de la restricción falsa | `0.024135437284` |
| Forma de $J$ | `(66, 60)` |
| Forma de $H$ | `(60, 60)` |
| Estados de la demostración | `103` |

La conclusión del código es:

```text
cada robot crea un mapa local

los mapas comienzan en marcos diferentes

los descriptores proponen lugares comunes

RANSAC estima T_WA_WB
y rechaza el alias falso

las restricciones inter-robot
conectan los dos componentes

la optimización conjunta
refina las poses de ambos robots

el robot B no cambia físicamente de lugar:
su mapa pasa a expresarse en el marco de A
```

---

### 6.8.46. Resultado visual

![SLAM multi-robot: mapas separados, lugares comunes y fusión](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/08_multi_robot_slam.png)

La imagen resume las tres fases del experimento.

#### Mapas separados

El primer panel muestra los grafos locales de A y B en sus sistemas de coordenadas independientes.

Cada trayectoria es coherente localmente, pero las coordenadas de ambos mapas todavía no pueden compararse directamente.

#### Lugares comunes y RANSAC

El segundo panel muestra las cuatro asociaciones candidatas.

Las tres correspondencias correctas apoyan una misma transformación rígida.

El candidato `c3` parece bueno por descriptor, pero queda rechazado porque su error geométrico no es compatible con los demás encuentros.

#### Mapas fusionados

El tercer panel expresa ambos mapas en el marco del robot A.

Las tres restricciones inter-robot conectan el grafo y Levenberg-Marquardt refina las dos trayectorias.

La imagen permite observar que:

```text
antes:
2 componentes conexas

después:
1 componente conexa
```

El mensaje visual principal es:

```text
los lugares comunes
relacionan los marcos locales

las restricciones inter-robot
conectan los grafos

la optimización conjunta
produce un mapa común
```

---

### 6.8.47. Vídeo o demostración visual

[08_multi_robot_slam.webm](https://github.com/user-attachments/assets/bb1654ca-a16e-4ef5-8628-e5a4ea92cbd7)

El vídeo graba toda la demostración desde la construcción de los mapas locales hasta la fusión final.

Primero aparece el robot A y se construyen progresivamente sus diez poses y nueve restricciones de odometría.

Después aparece el robot B en un sistema de coordenadas distinto y se construye su segundo pose graph.

En esta fase se muestran:

```text
robot A en W_A

robot B en W_B

dos grafos separados

dos componentes conexas
```

A continuación se presentan los cuatro candidatos de lugares comunes.

La animación destaca que `c3` tiene una distancia de descriptor pequeña y, por tanto, parece una asociación atractiva.

Después comienza RANSAC.

Se prueban las seis muestras mínimas formadas por pares de candidatos.

Cada hipótesis muestra:

```text
rotación estimada

traslación estimada

errores geométricos

inliers

outliers

RMSE
```

La mejor hipótesis obtiene:

```text
3 inliers

1 outlier

RMSE:
0.044857 m
```

El candidato falso queda rechazado.

Después se muestra la transformación inicial:

```math
\hat T_{W_AW_B}
```

El mapa B se desplaza y rota progresivamente hasta quedar expresado en el marco de A.

Este movimiento es únicamente una transformación de coordenadas:

```text
el robot B no se desplaza físicamente

cambia la representación de su mapa
```

A continuación se añaden las tres restricciones inter-robot:

```text
A_x2 ↔ B_x2

A_x5 ↔ B_x5

A_x8 ↔ B_x8
```

El contador de componentes cambia:

```text
2 → 1
```

Después comienza la optimización conjunta.

En cada iteración aparecen:

```text
coste

RMSE global

RMSE angular

error de traslación entre marcos

error angular entre marcos

damping

norma del incremento

peso de los factores inter-robot
```

El coste disminuye de:

```text
0.600566
```

a:

```text
0.194128
```

La optimización converge en seis iteraciones.

Finalmente se compara:

```text
mapas locales separados

alineación inicial de RANSAC

mapa global optimizado
```

También se muestra el encuentro falso hipotético:

```text
Mahalanobis:
103.582130

peso Huber:
0.024135

decisión real:
no añadir el factor
```

El vídeo termina mostrando simultáneamente:

```text
las dos trayectorias reales

las dos trayectorias estimadas

la transformación real

la transformación inicial

la transformación final

los inliers de RANSAC

el outlier rechazado

las restricciones inter-robot

la conectividad del grafo

las métricas antes y después
```

El mensaje final es:

```text
cada robot construye
un grafo local independiente

los lugares comunes
estiman la relación entre marcos

las restricciones inter-robot
conectan ambos grafos

la optimización conjunta
crea un mapa global coherente
```

---

### 6.8.48. Resumen rápido

- SLAM multi-robot combina mapas de varios agentes.
- Cada robot puede comenzar en un marco distinto.
- Dos mapas locales no son comparables directamente.
- Se necesita una transformación entre sistemas de coordenadas.
- Una restricción inter-robot conecta poses de robots diferentes.
- Los robots pueden encontrarse directamente.
- También pueden reconocer el mismo lugar en tiempos distintos.
- Un landmark compartido conecta indirectamente dos grafos.
- La asociación inter-robot debe verificarse geométricamente.
- Los descriptores generan candidatos.
- RANSAC estima una transformación robusta.
- En 2D la transformación tiene traslación y rotación.
- En 3D pertenece a $SE(3)$.
- En SLAM monocular puede requerirse $Sim(3)$.
- Una sola restricción completa puede alinear dos mapas.
- Varias restricciones aportan redundancia.
- La consistencia conjunta detecta contradicciones.
- Antes de fusionar existen dos componentes conexas.
- Después de una restricción válida puede existir una sola.
- Debe fijarse el gauge global.
- Puede utilizarse el marco del robot A.
- El robot B se transforma hacia el marco común.
- La alineación proporciona una inicialización.
- La optimización conjunta refina las trayectorias.
- Los priors locales deben interpretarse correctamente.
- Dos priors absolutos incompatibles causan conflicto.
- Las covarianzas deben acompañar a las restricciones.
- Una asociación falsa puede deformar ambos mapas.
- Los kernels robustos limitan su influencia.
- La robustez no sustituye la verificación.
- Los submapas reducen variables y comunicación.
- La fusión temprana corrige durante la exploración.
- La fusión tardía permite mayor autonomía.
- Una arquitectura centralizada usa un servidor.
- Una arquitectura descentralizada reparte el estado.
- Una arquitectura distribuida reparte la optimización.
- El ancho de banda condiciona qué datos se comparten.
- Los descriptores son más ligeros que las nubes densas.
- La latencia puede invalidar referencias antiguas.
- Los identificadores deben ser globalmente únicos.
- Las marcas temporales deben conservarse.
- La sincronización afecta a encuentros directos.
- Los mensajes duplicados no deben crear factores repetidos.
- La transformación debe aplicarse en el sentido correcto.
- La composición no es una suma simple.
- Deben medirse error de alineación y RMSE.
- El coste final no basta para validar la fusión.
- ROS2 puede transportar poses, mapas y restricciones.
- La visualización antes/después es esencial.
- El objetivo final es un grafo global coherente.

---

### 6.8.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Extiende SLAM de un robot a varios agentes |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Cada robot construye un pose graph local |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Un encuentro inter-robot actúa como cierre entre grafos |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam) | Los landmarks compartidos conectan mapas |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-error-de-observaci%C3%B3n-pose-landmark) | Permite crear factores compartidos mediante landmarks |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#66-asociaci%C3%B3n-de-datos) | Identifica lugares comunes entre robots |
| [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#67-funciones-robustas) | Atenúa restricciones inter-robot falsas |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Define nodos y factores del grafo global |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define residuos inter-robot |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Pondera transformaciones compartidas |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Refina el grafo multi-robot |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Construye el sistema global por bloques |
| Fusión de mapas | Alinea representaciones creadas por agentes diferentes |
| Transformación entre marcos | Relaciona $W_A$ y $W_B$ |
| $SE(2)$ | Modelo de transformación rígida plana |
| $SE(3)$ | Modelo de transformación rígida espacial |
| $Sim(3)$ | Añade una escala para mapas monoculares |
| RANSAC | Verifica correspondencias entre mapas |
| ICP | Alinea nubes o submapas |
| Scan matching | Estima transformaciones entre escaneos |
| Place recognition | Genera candidatos de lugares comunes |
| Loop closure inter-robot | Conecta poses de robots distintos |
| Landmarks compartidos | Crean factores comunes |
| Submapas | Reducen el tamaño del problema |
| Arquitectura centralizada | Un servidor mantiene el grafo global |
| Arquitectura descentralizada | Los robots comparten información entre pares |
| Optimización distribuida | Reparte el cálculo entre agentes |
| Consenso | Hace converger estimaciones locales |
| ROS2 | Transporta mensajes y coordina nodos robóticos |
| DDS | Capa de comunicación utilizada habitualmente por ROS2 |
| TF2 | Gestiona transformaciones entre marcos |
| Nav2 | Puede consumir mapas y poses compartidas |
| Map merge | Combina mapas de ocupación |
| Keyframes | Resumen observaciones útiles |
| Bag of words | Recupera lugares visualmente similares |
| Descriptores globales | Proponen coincidencias entre submapas |
| UWB | Puede proporcionar rangos inter-robot |
| AprilTags | Facilitan detección mutua |
| GNSS | Puede aportar un marco externo común |
| Privacy-aware SLAM | Limita la información compartida |
| Comunicación oportunista | Fusiona cuando existe enlace |
| Sistemas de enjambre | Extienden la cooperación a muchos agentes |
| Exploración cooperativa | Usa el mapa fusionado para repartir objetivos |
| Resolución de conflictos | Evita duplicidades e inconsistencias |
| Identificadores globales | Impiden colisiones entre variables |
| Sincronización temporal | Asocia mediciones a poses correctas |
| Robust kernels | Protegen frente a restricciones falsas |
| Switchable constraints | Permiten desactivar encuentros incorrectos |
| DCS | Escala dinámicamente restricciones dudosas |
| Métricas ATE y RPE | Evalúan trayectorias fusionadas |

---

### 6.8.50. Siguiente lectura recomendada

Después de comprender SLAM multi-robot, la continuidad natural es:

```text
grafo local A

grafo local B

detección de lugar común

estimación de transformación

verificación geométrica

restricción inter-robot

grafo global conectado

optimización conjunta

mapa fusionado
```

Las siguientes lecturas recomendadas son:

1. **Alineación rígida mediante SVD**  
   Para estimar rotación y traslación entre mapas.

2. **RANSAC para fusión de mapas**  
   Para rechazar correspondencias inter-robot falsas.

3. **SLAM en $SE(3)$**  
   Para extender el problema a robots aéreos y entornos tridimensionales.

4. **$Sim(3)$ y escala monocular**  
   Para fusionar mapas con escala desconocida.

5. **Optimización distribuida**  
   Para repartir el cálculo entre robots.

6. **Submapas y variables separadoras**  
   Para reducir comunicación y complejidad.

7. **ROS2, TF2 y comunicación DDS**  
   Para implementar intercambio de marcos y restricciones.

8. **Exploración cooperativa**  
   Para utilizar el mapa fusionado en planificación multi-robot.

> **Idea de continuidad:**  
> Cada robot puede construir un mapa local coherente sin conocer la posición de los demás. Cuando dos robots detectan un lugar común, estiman una transformación entre sus sistemas de coordenadas. Esa transformación se convierte en una restricción inter-robot que conecta los dos grafos. La optimización conjunta alinea las trayectorias, distribuye el error y produce un mapa común. La calidad de la fusión depende tanto de la geometría como de la asociación de datos, la incertidumbre, la robustez y la comunicación.

---

<a id="continuacion-en-grafos-6"></a>

## ➡️ Continuación de la hoja

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- **7. Herramientas, ejercicios y proyecto final.**
- **8. Resumen, códigos y conexiones.**

> **Siguiente lectura recomendada:**  
> [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-1-librerias-y-herramientas-de-optimizacion-de-grafos)

---

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)  
[⬅️ Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))  
[⬅️ Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))  
[⬅️ Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))  
[⬅️ Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
