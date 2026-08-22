<a id="inicio-grafos-5"></a>

# Grafos (5)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **6.3** y reúne el temario hasta **6.6**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Volver a Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))
- [Volver a Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))
- [Volver a Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

## ➡️ Páginas siguientes

- [Ir a Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- [Ir a Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))


<a id="indice-grafos-5"></a>

## 📑 Índice de esta página

6. [Continuación de Graph SLAM y SLAM basado en grafos](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](#6-6-asociacion-de-datos)


<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

Un loop closure reconoce que el robot ha vuelto a un lugar previamente visitado y añade una restricción de largo alcance al grafo.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.3. Loop closure o cierre de bucle"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 6.3.1. Intuición y problema

El proceso suele tener generación de candidatos, verificación geométrica y adición de la restricción. La verificación es crítica porque un cierre falso puede deformar el mapa.

### 6.3.2. Definición y estructura

El loop closure convierte una trayectoria casi abierta en un grafo con ciclos redundantes; esa redundancia permite estimar y redistribuir la deriva.

### 6.3.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 6.3.4. Ejemplo razonado

En SLAM visual, place recognition propone una keyframe antigua y la geometría verifica que ambas vistas son compatibles antes de insertar la restricción.

### 6.3.5. Aplicaciones

- place recognition
- LiDAR scan matching
- ORB-SLAM3
- Cartographer

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Loop closure o cierre de bucle** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Aceptar coincidencia visual sin verificación geométrica. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Añadir demasiados cierres correlacionados como independientes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No usar robustez frente a outliers. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un loop closure reconoce que el robot ha vuelto a un lugar previamente visitado y añade una restricción de largo alcance al grafo.

### 🔗 Conexiones con otros apartados

- [1.4 Ciclos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
- [6.7 Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)
- Vision por Computador

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Percepción** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-4-landmarks-en-slam)


---


<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

Un landmark es una entidad del entorno que puede observarse desde varias poses. Al incluirlo como variable, las observaciones conectan trayectoria y mapa explícito.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.4. Landmarks en SLAM"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 6.4.1. Intuición y problema

El grafo se vuelve bipartito en el sentido conceptual: variables de pose y variables de landmark, conectadas por factores de observación; además hay factores de movimiento/prior.

### 6.4.2. Definición y estructura

Observar el mismo landmark desde poses distintas crea acoplamiento y ayuda a reducir incertidumbre, siempre que la asociación sea correcta.

### 6.4.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 6.4.4. Ejemplo razonado

En visión, un punto 3D observado en varias keyframes actúa como landmark; en robótica pueden usarse AprilTags, esquinas o balizas.

### 6.4.5. Aplicaciones

- visual SLAM
- fiduciales
- mapping semántico
- bundle adjustment

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Landmarks en SLAM** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Crear un landmark nuevo para cada observación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Fusionar landmarks distintos por asociación agresiva. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ignorar la geometría/calibración del sensor. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un landmark es una entidad del entorno que puede observarse desde varias poses. Al incluirlo como variable, las observaciones conectan trayectoria y mapa explícito.

### 🔗 Conexiones con otros apartados

- [6.5 Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-5-error-de-observacion-pose-landmark)
- [6.6 Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-6-asociacion-de-datos)
- Vision por Computador

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [OpenCV/Open3D](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[6.5. Error de observación pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-5-error-de-observacion-pose-landmark)


---


<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

Una observación pose-landmark compara lo que el sensor midió con lo que debería medir dada la pose y la posición estimada del landmark.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.5. Error de observación pose-landmark"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 6.5.1. Intuición y problema

El modelo h(x_i,l_j) depende del sensor: rango/ángulo, píxel proyectado, posición relativa, etc. El residual se pondera con la incertidumbre de la observación.

### 6.5.2. Definición y estructura

Este factor conecta dos tipos de variable y su Jacobiano tiene bloques respecto a pose y landmark. En visión, la proyección depende también de calibración.

### 6.5.3. Formalización

Una forma compacta de expresar la idea central es:

```math
e_{ij}=z_{ij}-h(x_i,l_j)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 6.5.4. Ejemplo razonado

Para un sensor 2D de rango y bearing, se predicen distancia y ángulo desde la pose al landmark y se comparan con z.

### 6.5.5. Aplicaciones

- landmark SLAM
- AprilTags
- bundle adjustment
- sensor fusion

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Error de observación pose-landmark** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Calcular el error en coordenadas globales cuando la medición está en frame sensor. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No envolver el error angular. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ignorar calibración extrínseca. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Una observación pose-landmark compara lo que el sensor midió con lo que debería medir dada la pose y la posición estimada del landmark.

### 🔗 Conexiones con otros apartados

- Matrices de Transformación
- [6.4 Landmarks](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-4-landmarks-en-slam)
- [6.6 Asociación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-6-asociacion-de-datos)

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Sensores** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-6-asociacion-de-datos)


---


<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

La asociación de datos decide qué observación corresponde a qué entidad existente. Un backend perfecto no puede compensar asociaciones sistemáticamente equivocadas.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.6. Asociación de datos"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 6.6.1. Intuición y problema

Se combinan descriptores, proximidad geométrica, gating estadístico y consistencia temporal. En SLAM visual se emparejan características; en LiDAR se busca correspondencia geométrica.

### 6.6.2. Definición y estructura

El problema tiene dimensión combinatoria: cuanto más ambiguo el entorno, más importante es usar múltiples evidencias y rechazar candidatos dudosos.

### 6.6.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 6.6.4. Ejemplo razonado

Dos puertas visualmente idénticas pueden provocar una asociación falsa; la geometría global o una estimación de pose ayuda a descartar la correspondencia incompatible.

### 6.6.5. Aplicaciones

- SLAM visual
- tracking
- multi-target
- loop closure

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Asociación de datos** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Asociar solo por descriptor. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar umbrales sin considerar incertidumbre. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No permitir 'sin asociación'. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

La asociación de datos decide qué observación corresponde a qué entidad existente. Un backend perfecto no puede compensar asociaciones sistemáticamente equivocadas.

### 🔗 Conexiones con otros apartados

- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
- [6.4 Landmarks](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-4-landmarks-en-slam)
- [6.7 Robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Probabilidad** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)


---


## ➡️ Continuación de la hoja

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))

- **6.7–7.2.** Funciones robustas → Ejemplos visuales y ejercicios.

### [Grafos (7) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))

- **8.1–8.9.** Objetivo y requisitos del Proyecto Final → Conclusiones y ampliaciones.

> **Siguiente lectura recomendada:** [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)

---

[⬆️ Volver al índice de esta página](#indice-grafos-5)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
