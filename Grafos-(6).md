<a id="inicio-grafos-6"></a>

# Grafos (6)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **6.7** y reúne el temario hasta **7.2**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Volver a Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))
- [Volver a Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))
- [Volver a Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))
- [Volver a Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

## ➡️ Páginas siguientes

- [Ir a Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))


<a id="indice-grafos-6"></a>

## 📑 Índice de esta página

6. [Continuación de Graph SLAM y SLAM basado en grafos](#6-7-funciones-robustas)
   - [6.7. Funciones robustas](#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)

7. [Herramientas, experimentación y ejercicios](#7-herramientas-experimentacion-y-ejercicios)
   - [7.1. Librerías y herramientas](#7-1-librerias-y-herramientas)
   - [7.2. Ejemplos visuales y ejercicios](#7-2-ejemplos-visuales-y-ejercicios)


<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

Las pérdidas robustas reducen la influencia de residuales extremos para que un outlier no domine toda la solución.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.7. Funciones robustas"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 6.7.1. Intuición y problema

En lugar de penalizar siempre s=eᵀΩe linealmente en s, se aplica rho(s) con crecimiento más lento en la región de outliers. Huber y Cauchy son ejemplos comunes.

### 6.7.2. Definición y estructura

La robustificación no sustituye la asociación de datos: limita daño, pero demasiados factores falsos aún pueden producir una solución incorrecta.

### 6.7.3. Formalización

Una forma compacta de expresar la idea central es:

```math
F(x)=\sum_k \rho_k\!\left(e_k^\top\Omega_k e_k\right)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 6.7.4. Ejemplo razonado

Comparar optimización cuadrática frente a Cauchy con un loop closure falso muestra cómo la segunda evita que una única arista arrastre toda la trayectoria.

### 6.7.5. Aplicaciones

- loop closure
- regresión robusta
- bundle adjustment

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Funciones robustas** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar una escala de robustez arbitraria. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Creer que cualquier outlier queda eliminado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Aplicar robustez sin revisar distribución de residuales. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Las pérdidas robustas reducen la influencia de residuales extremos para que un outlier no domine toda la solución.

### 🔗 Conexiones con otros apartados

- [5.3 Coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
- Ceres/SciPy

### 🌐 Posibles relaciones con otras disciplinas

- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Estadística** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-8-slam-multi-robot)


---


<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

En SLAM multi-robot cada robot puede construir inicialmente su propio subgrafo. Las observaciones inter-robot o lugares comunes crean factores que permiten alinear y fusionar mapas.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.8. SLAM multi-robot"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 6.8.1. Intuición y problema

Antes de conectar dos subgrafos puede existir una transformación gauge desconocida entre sus marcos. Una restricción inter-robot suficientemente informativa alinea ambos sistemas.

### 6.8.2. Definición y estructura

La conectividad y la calidad de esas restricciones determinan si el problema conjunto es observable y robusto.

### 6.8.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 6.8.4. Ejemplo razonado

Dos robots exploran plantas distintas y se encuentran en un pasillo común. Una detección mutua o un lugar compartido añade la arista que une sus grafos.

### 6.8.5. Aplicaciones

- exploración cooperativa
- fusión de mapas
- swarm robotics

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **SLAM multi-robot** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Fusionar mapas sin estimar transformación entre frames. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Dar por correcta una coincidencia inter-robot ambigua. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No detectar componentes desconectadas. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

En SLAM multi-robot cada robot puede construir inicialmente su propio subgrafo. Las observaciones inter-robot o lugares comunes crean factores que permiten alinear y fusionar mapas.

### 🔗 Conexiones con otros apartados

- [3.7 Union-Find](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)
- [5.5 Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)
- Matrices de Transformación

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Sistemas distribuidos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Multi-robot** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[7.1. Librerías y herramientas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-1-librerias-y-herramientas)


---


## 📝 Mini resumen del apartado 6

El apartado **6. Graph SLAM y SLAM basado en grafos** conecta los siguientes conceptos:
- **6.1. Introducción a SLAM**
- **6.2. Pose Graph SLAM**
- **6.3. Loop closure o cierre de bucle**
- **6.4. Landmarks en SLAM**
- **6.5. Error de observación pose-landmark**
- **6.6. Asociación de datos**
- **6.7. Funciones robustas**
- **6.8. SLAM multi-robot**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="7-herramientas-experimentacion-y-ejercicios"></a>

# 7. Herramientas, experimentación y ejercicios

## 📚 Bibliografía y enlaces de interés

- [NetworkX — Reference](https://networkx.org/documentation/stable/reference/index.html) — API general para crear, analizar y visualizar grafos desde Python.
- [SciPy — Optimization](https://docs.scipy.org/doc/scipy/tutorial/optimize.html) — Herramientas numéricas para optimización y mínimos cuadrados.
- [GTSAM — Documentation](https://gtsam.org/docs/) — Librería especializada en factor graphs, estimación y SLAM.
- [OMPL — Available Planners](https://ompl.kavrakilab.org/planners.html) — Referencia de algoritmos de planificación para experimentar con grafos de estados y roadmaps.

## 🧠 Mapa del apartado 7

```mermaid
flowchart LR
    S7["7. Herramientas, experimentación y ejercicios"]
    S7 --> N7_1["7.1. Librerías y herramientas"]
    S7 --> N7_2["7.2. Ejemplos visuales y ejercicios"]
    click N7_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-1-librerias-y-herramientas" "Ir a 7.1"
    click N7_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-2-ejemplos-visuales-y-ejercicios" "Ir a 7.2"
```


<a id="7-1-librerias-y-herramientas"></a>

## 7.1. Librerías y herramientas

El objetivo de esta sección es reconocer qué herramienta encaja en cada capa sin convertir la hoja en un manual duplicado de APIs.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["7.1. Librerías y herramientas"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 7.1.1. Intuición y problema

NetworkX facilita algoritmos y prototipos de grafos; NumPy/SciPy cubren cálculo numérico; GTSAM/g2o/Ceres abordan optimización y factor graphs; OMPL/MoveIt/Nav2 conectan grafos con planificación robótica.

### 7.1.2. Definición y estructura

La herramienta no sustituye la formulación. Antes de llamar a una función hay que saber qué representan nodos, aristas, pesos, residual e incertidumbre.

### 7.1.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 7.1.4. Ejemplo razonado

Un prototipo educativo puede empezar con NetworkX y scipy.optimize.least_squares; una implementación SLAM real puede migrar a GTSAM/g2o/Ceres.

### 7.1.5. Aplicaciones

- prototipado
- validación
- benchmarking
- robótica real

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Librerías y herramientas** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Elegir librería antes de formular el problema. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Copiar una API sin entender frames/convenciones. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Duplicar documentación oficial dentro de esta wiki. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El objetivo de esta sección es reconocer qué herramienta encaja en cada capa sin convertir la hoja en un manual duplicado de APIs.

### 🔗 Conexiones con otros apartados

- [2.1 Representación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)
- 5 Optimización
- 6 Graph SLAM

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[7.2. Ejemplos visuales y ejercicios](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-2-ejemplos-visuales-y-ejercicios)


---


<a id="7-2-ejemplos-visuales-y-ejercicios"></a>

## 7.2. Ejemplos visuales y ejercicios

Los ejercicios deben comprobar comprensión y no solo sintaxis. Conviene alternar problemas manuales, predicción de resultados, implementación y diagnóstico.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["7.2. Ejemplos visuales y ejercicios"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 7.2.1. Intuición y problema

Una progresión útil es: identificar nodos/aristas → representar → recorrer → calcular caminos → analizar ciclos/MST → formular restricciones → optimizar un pose graph.

### 7.2.2. Definición y estructura

Los tests automáticos deben comparar propiedades invariantes y resultados conocidos: distancias, conectividad, coste final, reducción de error y reproducibilidad con semilla fija.

### 7.2.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 7.2.4. Ejemplo razonado

Un ejercicio puede entregar un grafo con un error deliberado de peso o dirección y pedir explicar por qué A* produce una ruta inesperada.

### 7.2.5. Aplicaciones

- aprendizaje
- regresión de código
- validación de algoritmos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Ejemplos visuales y ejercicios** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Tests que solo verifican que el programa no falla. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ejercicios sin solución razonada. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Comparar floats con igualdad exacta. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Los ejercicios deben comprobar comprensión y no solo sintaxis. Conviene alternar problemas manuales, predicción de resultados, implementación y diagnóstico.

### 🔗 Conexiones con otros apartados

- Programación/Testing
- 8 Proyecto Final

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Métodos numéricos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.1. Objetivo y requisitos del Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-1-objetivo-y-requisitos-del-proyecto-final)


---


## 📝 Mini resumen del apartado 7

El apartado **7. Herramientas, experimentación y ejercicios** conecta los siguientes conceptos:
- **7.1. Librerías y herramientas**
- **7.2. Ejemplos visuales y ejercicios**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

## ➡️ Continuación de la hoja

### [Grafos (7) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))

- **8.1–8.9.** Objetivo y requisitos del Proyecto Final → Conclusiones y ampliaciones.

> **Siguiente lectura recomendada:** [8.1. Objetivo y requisitos del Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-1-objetivo-y-requisitos-del-proyecto-final)

---

[⬆️ Volver al índice de esta página](#indice-grafos-6)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
