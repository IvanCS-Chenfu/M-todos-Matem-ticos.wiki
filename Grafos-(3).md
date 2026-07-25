<a id="grafos-3"></a>

# Grafos (3)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **4.5** y reúne el resto del temario hasta el apartado **8.4**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

---

<a id="indice-grafos-3"></a>

## 📑 Índice de esta tercera página

4. **Continuación de grafos aplicados a robótica**
   - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](#6-6-asociacion-de-datos)
   - [6.7. Funciones robustas](#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)

7. [Herramientas, ejercicios y proyecto final](#7-herramientas-ejercicios-y-proyecto-final)
   - [7.1. Librerías y herramientas de optimización de grafos](#7-1-librerias-y-herramientas-de-optimizacion-de-grafos)
   - [7.2. Ejemplos visuales y ejercicios básicos](#7-2-ejemplos-visuales-y-ejercicios-basicos)
   - [7.3. Proyecto final: Graph SLAM 2D guiado](#7-3-proyecto-final-graph-slam-2d-guiado)

8. [Resumen, códigos y conexiones](#8-resumen-codigos-y-conexiones)
   - [8.1. Ideas principales](#8-1-ideas-principales)
   - [8.2. Tabla de códigos y demos](#8-2-tabla-de-codigos-y-demos)
   - [8.3. Conexiones con otras páginas](#8-3-conexiones-con-otras-paginas)
   - [8.4. Posibles relaciones con otras disciplinas](#8-4-posibles-relaciones-con-otras-disciplinas)

---

<a id="4-5-grafos-de-conocimiento-y-grafos-semanticos"></a>

## 4.5. Grafos de conocimiento y grafos semánticos

Un robot no solo necesita conocer coordenadas, distancias o trayectorias. También debe representar **qué objetos existen**, **dónde se encuentran**, **qué propiedades tienen**, **cómo se relacionan entre sí** y **qué acciones pueden realizarse sobre ellos**.

Un grafo semántico permite expresar este conocimiento mediante entidades y relaciones:

- los vértices representan objetos, lugares, personas, robots, clases o conceptos;
- las aristas representan relaciones con significado;
- las etiquetas indican qué tipo de relación une a cada par de entidades;
- los atributos almacenan propiedades como color, tamaño, identificador o nivel de confianza;
- las consultas permiten recuperar información útil para percepción, razonamiento y planificación.

Por ejemplo:

```text
taza ──está_encima_de──> mesa
mesa ──está_en──> cocina
persona ──quiere──> taza
robot ──puede_agarrar──> taza
taza ──es_un──> recipiente
```

El grafo no se limita a almacenar datos aislados. Permite combinar hechos para responder preguntas como:

```text
¿Dónde está la taza que quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué objetos hay en la cocina?
¿Qué acción debería ejecutarse para entregar la taza?
```

```mermaid
flowchart LR
    A["4.5. Grafos de conocimiento y grafos semánticos"]
    B["Entidades y relaciones"]
    C["Triples semánticas"]
    D["Percepción y actualización"]
    E["Consultas e inferencia"]
    F["Planificación de tareas e IA"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#457-qué-representa-un-vértice"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#456-representación-mediante-triples"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4519-de-la-percepción-al-grafo"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4525-consultas-sobre-el-grafo"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4532-relación-con-la-planificación-de-tareas"
```

### 4.5.1. Idea central

Un robot percibe el mundo mediante sensores, pero los sensores producen medidas:

```text
imagen
nube de puntos
distancia
pose
detección
segmentación
```

Para actuar de forma inteligente, esas medidas deben convertirse en conocimiento interpretable.

Por ejemplo, una cámara puede detectar una región rectangular y clasificarla como «taza». Sin embargo, el robot también necesita saber:

- que se trata de un objeto concreto;
- que está sobre una mesa;
- que la mesa se encuentra en la cocina;
- que una persona quiere esa taza;
- que la taza puede agarrarse;
- que está limpia o sucia;
- que puede contener líquido;
- que no debe confundirse con otras tazas.

El grafo semántico organiza toda esa información alrededor de entidades y relaciones explícitas.

### 4.5.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir entre datos sensoriales y conocimiento semántico;
2. representar objetos, lugares y agentes mediante vértices;
3. representar relaciones mediante aristas dirigidas y etiquetadas;
4. interpretar una relación como una triple sujeto–predicado–objeto;
5. distinguir entre clases e instancias;
6. diferenciar atributos de relaciones;
7. representar relaciones espaciales, funcionales y sociales;
8. almacenar confianza, procedencia y tiempo;
9. actualizar el grafo cuando cambia el entorno;
10. realizar consultas mediante recorridos y patrones;
11. obtener nuevos hechos mediante reglas de inferencia;
12. relacionar percepción, planificación de tareas e inteligencia artificial.

### 4.5.3. Del mundo físico al mundo semántico

Una representación geométrica responde preguntas como:

```text
¿Dónde está el objeto?
¿Cuál es su pose?
¿A qué distancia se encuentra?
```

Una representación semántica responde preguntas como:

```text
¿Qué es el objeto?
¿Para qué sirve?
¿A quién pertenece?
¿Qué relación mantiene con otros objetos?
¿Qué puede hacer el robot con él?
```

Ambas representaciones son complementarias.

| Representación geométrica | Representación semántica |
|---|---|
| Coordenadas | Identidad |
| Distancias | Clases |
| Poses | Propiedades |
| Obstáculos | Funciones |
| Trayectorias | Relaciones |
| Colisiones | Contexto |
| Mapas métricos | Significado |

Un robot doméstico puede necesitar ambas:

```text
Semántica: la taza está sobre la mesa de la cocina
Geometría: la taza está en (x, y, z) respecto al mapa
```

### 4.5.4. Grafo semántico y grafo de conocimiento

Los términos están relacionados, aunque no siempre se utilizan exactamente igual.

Un **grafo semántico** destaca que las relaciones poseen un significado explícito:

```text
taza ──encima_de──> mesa
```

Un **grafo de conocimiento** suele incluir además:

- identificadores persistentes;
- clases y jerarquías;
- propiedades;
- procedencia;
- reglas;
- consultas;
- integración de múltiples fuentes;
- información temporal;
- mecanismos de inferencia.

En este apartado se utilizará una interpretación práctica:

> Un grafo de conocimiento robótico es un grafo semántico que almacena entidades del entorno, relaciones significativas y metadatos suficientes para consultar, actualizar y utilizar ese conocimiento.

### 4.5.5. Modelo formal

Un grafo semántico dirigido y etiquetado puede escribirse como:

\[
G=(V,E,\tau_V,\tau_E,A)
\]

donde:

- \(V\) es el conjunto de entidades;
- \(E\subseteq V\times V\) es el conjunto de relaciones;
- \(\tau_V\) asigna un tipo a cada vértice;
- \(\tau_E\) asigna una etiqueta semántica a cada arista;
- \(A\) contiene atributos y metadatos.

Ejemplo:

```text
V = {taza_1, mesa_1, cocina, robot, persona_1}
```

```text
E = {
    taza_1 → mesa_1,
    mesa_1 → cocina,
    persona_1 → taza_1,
    robot → taza_1
}
```

Las etiquetas aclaran el significado:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
persona_1 ──quiere──> taza_1
robot ──puede_agarrar──> taza_1
```

### 4.5.6. Representación mediante triples

Una relación semántica puede representarse como una triple:

\[
(\text{sujeto},\text{predicado},\text{objeto})
\]

Por ejemplo:

```text
(taza_1, encima_de, mesa_1)
```

donde:

- `taza_1` es el sujeto;
- `encima_de` es el predicado;
- `mesa_1` es el objeto de la relación.

Otros ejemplos:

```text
(mesa_1, está_en, cocina)
(persona_1, quiere, taza_1)
(robot, puede_agarrar, taza_1)
(taza_1, es_un, recipiente)
```

Las triples permiten representar conocimiento de forma legible, modular y fácil de consultar.

### 4.5.7. Qué representa un vértice

Un vértice puede representar:

- un objeto físico;
- un lugar;
- una persona;
- un robot;
- una clase;
- una categoría;
- una acción;
- una capacidad;
- un estado;
- una observación;
- una misión;
- un concepto abstracto.

Ejemplos de objetos:

```text
taza_1
mesa_1
botella_2
puerta_1
```

Ejemplos de lugares:

```text
cocina
salón
zona_de_carga
estantería_A
```

Ejemplos de agentes:

```text
robot_1
persona_1
operador
```

Ejemplos de clases:

```text
Taza
Recipiente
Mueble
Habitación
RobotMóvil
```

### 4.5.8. Qué representa una arista

Una arista representa una relación entre dos entidades.

Puede expresar:

- posición relativa;
- pertenencia;
- contención;
- proximidad;
- conexión;
- clasificación;
- composición;
- propiedad;
- capacidad;
- intención;
- posesión;
- interacción;
- dependencia;
- observación;
- causalidad.

Ejemplos:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
robot_1 ──observa──> taza_1
persona_1 ──quiere──> taza_1
taza_1 ──pertenece_a──> persona_1
robot_1 ──puede_agarrar──> taza_1
```

El nombre de la relación debe ser preciso y mantener una dirección consistente.

### 4.5.9. Grafo dirigido, etiquetado y posiblemente múltiple

Las relaciones semánticas suelen ser dirigidas.

```text
taza_1 ──encima_de──> mesa_1
```

no significa lo mismo que:

```text
mesa_1 ──encima_de──> taza_1
```

Además, dos entidades pueden mantener varias relaciones simultáneas:

```text
taza_1 ──encima_de──> mesa_1
taza_1 ──está_en──> cocina
taza_1 ──cerca_de──> robot_1
```

Por ello, un modelo práctico puede utilizar un multigrafo dirigido:

```python
nx.MultiDiGraph()
```

Esto permite almacenar varias aristas con etiquetas distintas entre el mismo par de vértices.

### 4.5.10. Clases e instancias

Una **clase** describe un tipo general:

```text
Taza
Mesa
Habitación
Persona
Robot
```

Una **instancia** representa una entidad concreta:

```text
taza_1
mesa_cocina
cocina
persona_ana
robot_asistente
```

La relación `es_un` conecta una instancia con su clase:

```text
taza_1 ──es_un──> Taza
mesa_cocina ──es_un──> Mesa
robot_asistente ──es_un──> Robot
```

Esta distinción permite preguntar:

```text
¿Qué entidades son tazas?
¿Qué objetos pertenecen a la clase Recipiente?
¿Qué robots tienen capacidad de manipulación?
```

### 4.5.11. Jerarquías semánticas

Las clases pueden organizarse mediante relacio

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

> **Estado:** apartado preparado para su desarrollo.

Base matemática para formular y resolver grafos de restricciones y problemas de estimación.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo nodos y aristas pasan a representar variables y restricciones matemáticas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

> **Estado:** apartado preparado para su desarrollo.

Definirá las cantidades estimadas, las observaciones disponibles y los residuos entre predicción y medida.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-3-funciones-de-coste-y-minimos-cuadrados"></a>

## 5.3. Funciones de coste y mínimos cuadrados

> **Estado:** apartado preparado para su desarrollo.

Mostrará cómo combinar errores en una función objetivo y minimizarla mediante mínimos cuadrados.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-4-incertidumbre-covarianza-y-matriz-de-informacion"></a>

## 5.4. Incertidumbre, covarianza y matriz de información

> **Estado:** apartado preparado para su desarrollo.

Relacionará la confianza de las mediciones con matrices de covarianza e información.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

> **Estado:** apartado preparado para su desarrollo.

Explicará por qué algunas variables deben fijarse o recibir información previa para eliminar ambigüedades.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

> **Estado:** apartado preparado para su desarrollo.

Introducirá la linealización iterativa y métodos habituales para resolver funciones de coste no lineales.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

> **Estado:** apartado preparado para su desarrollo.

Estudiará derivadas, bloques jacobianos y la estructura dispersa que permite optimizar grafos grandes.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-graph-slam-y-slam-basado-en-grafos"></a>

# 6. Graph SLAM y SLAM basado en grafos

> **Estado:** apartado preparado para su desarrollo.

Aplicación de grafos de restricciones a la estimación conjunta de trayectoria y mapa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-1-introduccion-a-slam"></a>

## 6.1. Introducción a SLAM

> **Estado:** apartado preparado para su desarrollo.

Presentará el problema de localizar un robot mientras construye simultáneamente un mapa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-2-pose-graph-slam"></a>

## 6.2. Pose Graph SLAM

> **Estado:** apartado preparado para su desarrollo.

Modelará las poses como nodos y las mediciones relativas como aristas sujetas a optimización.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo reconocer lugares revisitados y corregir la deriva acumulada.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

> **Estado:** apartado preparado para su desarrollo.

Añadirá puntos de referencia del entorno y sus observaciones al grafo de estimación.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

> **Estado:** apartado preparado para su desarrollo.

Formulará el residuo entre una observación real y la predicción obtenida desde una pose y un landmark.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

> **Estado:** apartado preparado para su desarrollo.

Estudiará cómo decidir qué observaciones corresponden al mismo elemento del entorno.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

> **Estado:** apartado preparado para su desarrollo.

Introducirá mecanismos para reducir el efecto de medidas erróneas y asociaciones incorrectas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

> **Estado:** apartado preparado para su desarrollo.

Tratará la relación y fusión de trayectorias, mapas y restricciones procedentes de varios robots.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

> **Estado:** apartado preparado para su desarrollo.

Recursos prácticos para implementar, visualizar y experimentar con algoritmos y optimización de grafos.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

> **Estado:** apartado preparado para su desarrollo.

Recopilará librerías de Python, ROS2 y herramientas especializadas para grafos y Graph SLAM.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

> **Estado:** apartado preparado para su desarrollo.

Incluirá ejercicios progresivos, figuras, animaciones y comprobaciones de resultados.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

---

## ⬅️ Volver a las páginas anteriores

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

También puedes regresar directamente a:

- [Índice de Grafos (3)](#indice-grafos-3)
- [Índice de Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#indice-grafos-2)
- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)