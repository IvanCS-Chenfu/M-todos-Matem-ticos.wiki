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

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#45-grafos-de-conocimiento-y-grafos-semánticos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#457-qué-representa-un-vértice"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#456-representación-mediante-triples"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4519-de-la-percepción-al-grafo"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4525-consultas-sobre-el-grafo"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4532-relación-con-la-planificación-de-tareas"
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

Las clases pueden organizarse mediante relaciones de especialización.

```text
Taza ──subclase_de──> Recipiente
Recipiente ──subclase_de──> Objeto
Mesa ──subclase_de──> Mueble
Mueble ──subclase_de──> Objeto
```

Si:

```text
taza_1 ──es_un──> Taza
Taza ──subclase_de──> Recipiente
```

puede inferirse:

```text
taza_1 ──es_un──> Recipiente
```

La jerarquía evita repetir manualmente todas las categorías generales.

### 4.5.12. Relaciones de composición

Las relaciones de composición describen que una entidad forma parte de otra.

```text
asa_taza_1 ──parte_de──> taza_1
cajón_1 ──parte_de──> mesa_1
rueda_izquierda ──parte_de──> robot_1
```

Debe distinguirse entre:

- `parte_de`;
- `contenido_en`;
- `encima_de`;
- `pertenece_a`.

Por ejemplo, una taza sobre una mesa no forma parte de la mesa.

### 4.5.13. Relaciones espaciales

Las relaciones espaciales expresan la posición cualitativa entre entidades:

```text
encima_de
debajo_de
dentro_de
fuera_de
delante_de
detrás_de
a_la_izquierda_de
a_la_derecha_de
cerca_de
lejos_de
junto_a
```

Estas relaciones pueden obtenerse a partir de medidas geométricas.

Por ejemplo:

```text
z_taza > z_mesa
distancia(taza, mesa) < umbral
```

puede producir:

```text
taza_1 ──encima_de──> mesa_1
```

La relación semántica resume una condición geométrica más compleja.

### 4.5.14. Contención y soporte

En robótica doméstica son especialmente útiles:

```text
está_en
dentro_de
encima_de
soportado_por
```

Ejemplo:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
```

A partir de ambas relaciones puede deducirse que la taza está en la cocina, siempre que la regla utilizada sea válida para ese modelo.

No todas las relaciones espaciales deben propagarse automáticamente. Por ejemplo, que una cuchara esté cerca de una taza y la taza esté cerca de una mesa no garantiza que la cuchara esté cerca de la mesa bajo cualquier umbral.

### 4.5.15. Relaciones funcionales

Las relaciones funcionales indican para qué sirve una entidad o qué acciones admite.

```text
taza_1 ──puede_contener──> líquido
mesa_1 ──puede_soportar──> objeto
puerta_1 ──puede_abrirse_con──> manilla
```

También pueden vincular agentes y objetos:

```text
robot_1 ──puede_agarrar──> taza_1
robot_1 ──puede_empujar──> caja_1
persona_1 ──puede_utilizar──> taza_1
```

Estas relaciones resultan útiles para seleccionar acciones durante la planificación.

### 4.5.16. Agentes, deseos e intenciones

El grafo puede representar relaciones sociales o de intención:

```text
persona_1 ──quiere──> taza_1
persona_1 ──se_encuentra_en──> salón
robot_1 ──asiste_a──> persona_1
```

Una misión podría derivarse de estas relaciones:

```text
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
```

Por tanto:

```text
robot_1 debe entregar taza_1 a persona_1
```

La última afirmación no debe añadirse sin una regla o un planificador que justifique la decisión.

### 4.5.17. Atributos y relaciones

No toda información necesita convertirse en una arista.

Un atributo puede almacenarse dentro del vértice:

```python
{
    "color": "rojo",
    "material": "cerámica",
    "confianza": 0.94,
}
```

Una relación conecta entidades:

```text
taza_1 ──encima_de──> mesa_1
```

Una regla práctica:

- utilizar atributos para valores simples;
- utilizar aristas cuando el valor sea otra entidad relevante;
- utilizar un vértice adicional cuando el valor necesite identidad, relaciones o metadatos propios.

Por ejemplo, `color="rojo"` puede ser un atributo. Sin embargo, si se desea razonar sobre colores, `Rojo` puede modelarse como una entidad.

### 4.5.18. Identidad persistente de los objetos

El robot puede observar una taza en distintos instantes.

Las detecciones:

```text
detección_17
detección_25
detección_31
```

podrían corresponder al mismo objeto físico:

```text
taza_1
```

El sistema necesita resolver la asociación de identidad mediante:

- posición;
- apariencia;
- clase;
- tamaño;
- color;
- descriptor visual;
- historial de movimiento;
- contexto.

Sin identidad persistente, el grafo acumularía duplicados y produciría razonamientos incorrectos.

### 4.5.19. De la percepción al grafo

Una posible cadena de procesamiento es:

```text
Cámara o sensor
        ↓
Detección
        ↓
Clasificación
        ↓
Estimación de pose
        ↓
Asociación con una entidad existente
        ↓
Actualización del grafo
```

Por ejemplo, OpenCV o un detector de objetos puede producir:

```text
clase = taza
confianza = 0.94
caja = (...)
posición = (...)
```

El módulo semántico transforma esa observación en:

```text
taza_1 ──es_un──> Taza
taza_1 ──encima_de──> mesa_1
taza_1 ──observada_por──> cámara_frontal
```

### 4.5.20. Incertidumbre y confianza

La percepción no es perfecta.

Una relación puede almacenar:

```python
{
    "confidence": 0.82,
    "source": "camera_front",
    "timestamp": 125.4,
}
```

Ejemplo:

```text
taza_1 ──encima_de [confianza=0.82]──> mesa_1
```

El robot puede utilizar umbrales:

```text
confianza alta: utilizar directamente
confianza media: solicitar una nueva observación
confianza baja: no activar una tarea crítica
```

La confianza no sustituye a la validación física cuando la seguridad es importante.

### 4.5.21. Procedencia del conocimiento

Un hecho puede proceder de:

- una cámara;
- un lidar;
- una base de datos;
- una persona;
- otro robot;
- una regla de inferencia;
- un planificador;
- una observación anterior.

Conviene almacenar la procedencia:

```text
fuente
instante
sensor
algoritmo
versión
nivel de confianza
```

Dos fuentes pueden discrepar:

```text
cámara: taza_1 está sobre mesa_1
persona: taza_1 está dentro del armario
```

El sistema debe decidir cuál es más reciente o fiable.

### 4.5.22. Actualización del grafo

El entorno cambia:

- un objeto se mueve;
- una puerta se abre;
- una persona cambia de habitación;
- una taza se introduce en un armario;
- el robot agarra un objeto;
- una observación anterior deja de ser válida.

La actualización debe:

1. localizar la entidad;
2. comprobar si ya existe;
3. retirar o invalidar relaciones incompatibles;
4. añadir nuevas relaciones;
5. actualizar atributos;
6. conservar el historial si es necesario;
7. registrar la fuente y el instante.

Ejemplo:

```text
Antes:
taza_1 ──encima_de──> mesa_1

Después del agarre:
robot_1 ──sostiene──> taza_1
```

La relación anterior debería eliminarse o marcarse como pasada.

### 4.5.23. Conocimiento temporal

Un hecho puede ser verdadero solo durante un intervalo.

```text
taza_1 está_encima_de mesa_1 desde t=10 hasta t=42
robot_1 sostiene taza_1 desde t=42
```

Puede almacenarse:

- instante de creación;
- instante de última observación;
- intervalo de validez;
- estado actual o histórico;
- caducidad.

Esto permite responder:

```text
¿Dónde estaba la taza antes de que el robot la agarrara?
¿Cuándo se observó por última vez?
¿Qué relaciones siguen vigentes?
```

### 4.5.24. Mundo abierto y mundo cerrado

En una interpretación de **mundo cerrado**, lo que no aparece en el grafo se considera falso.

```text
No existe la relación robot_1 puede_agarrar caja_1
→ el robot no puede agarrarla
```

En una interpretación de **mundo abierto**, la ausencia significa que no se conoce la respuesta.

```text
No existe la relación
→ puede ser falso o simplemente desconocido
```

Los grafos de conocimiento suelen beneficiarse de distinguir:

```text
verdadero
falso
desconocido
```

Esta diferencia es importante cuando la percepción es incompleta.

### 4.5.25. Consultas sobre el grafo

Una consulta busca entidades o patrones.

Ejemplos:

```text
¿Qué objetos están en la cocina?
¿Qué objetos quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué recipientes están sobre una mesa?
```

Una consulta puede convertirse en una búsqueda de patrones:

```text
?objeto ──está_en──> cocina
```

o:

```text
persona_1 ──quiere──> ?objeto
robot_1 ──puede_agarrar──> ?objeto
```

La segunda consulta busca objetos que la persona quiere y que el robot puede agarrar.

### 4.5.26. Vecindad semántica

Los vecinos de un vértice describen su contexto inmediato.

Para `taza_1` podrían aparecer:

```text
Taza
mesa_1
cocina
persona_1
robot_1
cerámica
```

Cada vecino puede estar conectado mediante una relación distinta.

La vecindad permite construir una descripción:

> `taza_1` es una taza de cerámica, está sobre `mesa_1`, se encuentra en la cocina, es deseada por `persona_1` y puede ser agarrada por `robot_1`.

### 4.5.27. Caminos semánticos

Un camino conecta hechos relacionados.

Ejemplo:

```text
robot_1
  ──está_en──> salón
  <──está_en── persona_1
  ──quiere──> taza_1
  ──encima_de──> mesa_1
  ──está_en──> cocina
```

Los caminos permiten responder preguntas indirectas:

```text
¿En qué habitación está el objeto que quiere la persona?
```

No todos los caminos tienen el mismo significado. Las etiquetas deben considerarse durante la consulta.

### 4.5.28. Inferencia

La inferencia añade conocimiento derivado a partir de hechos existentes.

Ejemplo:

```text
taza_1 encima_de mesa_1
mesa_1 está_en cocina
```

Regla:

```text
si X está encima de Y
y Y está en Z
entonces X está en Z
```

Resultado:

```text
taza_1 está_en cocina
```

El hecho derivado debe distinguirse de una observación directa y registrar qué regla lo produjo.

### 4.5.29. Relaciones transitivas y no transitivas

Una relación transitiva cumple:

\[
aRb \land bRc \Rightarrow aRc
\]

Ejemplo aproximado:

```text
asa_1 parte_de taza_1
taza_1 parte_de conjunto_1
```

Puede inferirse:

```text
asa_1 parte_de conjunto_1
```

Sin embargo, `cerca_de` no suele ser transitiva:

```text
A cerca_de B
B cerca_de C
```

no garantiza:

```text
A cerca_de C
```

Las reglas deben definirse según el significado real de cada relación.

### 4.5.30. Reglas semánticas

Una regla puede escribirse como:

```text
condiciones → conclusión
```

Ejemplo:

```text
X es_un Taza
Taza subclase_de Recipiente
→ X es_un Recipiente
```

Otro ejemplo:

```text
persona P quiere objeto O
robot R puede_agarrar O
O está_en lugar L
→ crear objetivo entregar(O, P)
```

La segunda regla mezcla conocimiento y planificación. Debe utilizarse con comprobaciones adicionales de seguridad, disponibilidad y permisos.

### 4.5.31. Consistencia del conocimiento

Un grafo puede contener contradicciones:

```text
taza_1 está_en cocina
taza_1 está_en dormitorio
```

Esto puede ser posible si:

- las observaciones tienen instantes distintos;
- una relación está desactualizada;
- existen dos fuentes;
- el objeto se encuentra en una zona compartida;
- la identidad se ha asociado incorrectamente.

La validación debe comprobar:

- relaciones incompatibles;
- clases contradictorias;
- duplicados;
- ciclos semánticos no permitidos;
- entidades sin identificador;
- referencias a entidades inexistentes;
- hechos caducados;
- valores fuera de rango.

### 4.5.32. Relación con la planificación de tareas

El grafo de conocimiento describe el mundo. El grafo de tareas describe qué debe hacer el robot.

Ejemplo:

```text
Conocimiento:
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
persona_1 está en salón
```

El planificador puede generar:

```text
ir a cocina
detectar taza_1
acercarse
agarrar taza_1
ir a salón
entregar taza_1
```

La planificación utiliza el conocimiento para:

- seleccionar objetivos;
- comprobar precondiciones;
- elegir objetos;
- localizar lugares;
- determinar capacidades;
- verificar resultados.

### 4.5.33. Ejemplo de robot doméstico

Supongamos un entorno con:

```text
robot_1
persona_1
taza_1
mesa_cocina
cocina
salón
```

Relaciones iniciales:

```text
taza_1 es_un Taza
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
persona_1 está_en salón
persona_1 quiere taza_1
robot_1 puede_agarrar taza_1
```

Consulta:

```text
¿Qué objeto quiere persona_1?
```

Resultado:

```text
taza_1
```

Consulta:

```text
¿Dónde se encuentra taza_1?
```

Razonamiento:

```text
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
```

Resultado:

```text
cocina
```

Este conocimiento puede activar una misión de recogida y entrega.

### 4.5.34. Anclaje o grounding

Una entidad simbólica debe estar conectada con el mundo físico.

```text
taza_1
```

no debe ser solo una palabra. Debe relacionarse con:

- una detección;
- una pose;
- un marco de referencia;
- una geometría;
- un identificador de seguimiento;
- una nube de puntos;
- una región de imagen.

Ejemplo:

```text
taza_1 ──tiene_pose──> pose_84
taza_1 ──observada_en──> detección_251
```

El anclaje permite que una consulta semántica termine en una acción física.

### 4.5.35. Lenguaje natural y grafos semánticos

Una instrucción humana puede transformarse en relaciones y objetivos.

Frase:

```text
Tráeme la taza roja de la cocina.
```

Información extraída:

```text
tipo = taza
color = rojo
lugar = cocina
acción = traer
destinatario = persona que habla
```

Consulta al grafo:

```text
?objeto es_un Taza
?objeto color rojo
?objeto está_en cocina
```

Después se crea una misión para el objeto que satisfaga el patrón.

El sistema debe manejar ambigüedades:

```text
hay dos tazas rojas
la taza no se ha observado recientemente
el objeto no puede agarrarse
```

### 4.5.36. Relación con OpenCV y percepción

OpenCV y otros sistemas de visión pueden proporcionar:

- detecciones;
- contornos;
- descriptores;
- seguimiento;
- estimación de pose;
- segmentación;
- relaciones geométricas.

El grafo semántico añade contexto:

```text
detección visual
        ↓
entidad persistente
        ↓
clase y propiedades
        ↓
relaciones con lugares y objetos
        ↓
uso en consultas y planificación
```

La percepción responde «qué se ha observado». El grafo intenta mantener «qué se sabe actualmente».

### 4.5.37. Mapas semánticos

Un mapa semántico combina geometría y significado.

Puede contener:

```text
cocina
salón
puerta
mesa
taza
zona transitable
zona de manipulación
```

Las relaciones topológicas pueden coexistir con las semánticas:

```text
cocina conectada_con pasillo
pasillo conectado_con salón
mesa_cocina está_en cocina
taza_1 encima_de mesa_cocina
```

El robot puede preguntar:

```text
¿Cómo llegar a la habitación que contiene la taza?
```

La consulta semántica encuentra la habitación y el grafo de navegación calcula el camino.

### 4.5.38. Integración futura con ROS 2

Una arquitectura futura podría separar:

```text
Nodos de percepción
        ↓
Gestor del grafo de conocimiento
        ↓
Servicio de consultas
        ↓
Planificador de tareas
        ↓
ROS 2 Actions y controladores
```

Los nodos de percepción publicarían observaciones. El gestor:

- asociaría identidades;
- actualizaría entidades;
- añadiría relaciones;
- retiraría hechos caducados;
- respondería consultas.

El planificador utilizaría el grafo sin necesitar conocer todos los detalles internos de los sensores.

### 4.5.39. RDF, OWL y SPARQL

En sistemas semánticos más formales pueden utilizarse tecnologías como:

- RDF para representar triples;
- OWL para definir ontologías y restricciones;
- SPARQL para consultar patrones.

La idea básica sigue siendo:

```text
sujeto ──predicado──> objeto
```

Para este temario no es necesario implementar inicialmente un sistema completo de web semántica. Un grafo de NetworkX permite explicar los conceptos fundamentales de forma visual y accesible.

### 4.5.40. Grafos de propiedades

Un grafo de propiedades almacena:

- atributos en los vértices;
- atributos en las aristas;
- etiquetas de tipo;
- relaciones dirigidas.

Ejemplo conceptual:

```python
grafo.add_node(
    "taza_1",
    tipo="objeto",
    clase="Taza",
    color="rojo",
)

grafo.add_edge(
    "taza_1",
    "mesa_1",
    relacion="encima_de",
    confianza=0.92,
)
```

Este modelo resulta natural para un ejemplo educativo en Python.

### 4.5.41. Representaciones aprendidas

En aplicaciones avanzadas, los vértices y relaciones pueden transformarse en vectores numéricos.

Estas representaciones pueden utilizarse para:

- recomendar relaciones probables;
- detectar entidades similares;
- completar enlaces ausentes;
- clasificar objetos;
- recuperar información aproximada.

Sin embargo, una predicción aprendida no debe confundirse con un hecho observado. Debe conservar:

- puntuación;
- procedencia;
- modelo utilizado;
- estado de validación.

### 4.5.42. Errores comunes

#### Confundir detecciones con objetos persistentes

Varias detecciones pueden pertenecer a la misma entidad.

#### Utilizar nombres ambiguos

`taza` no identifica una taza concreta. Es preferible `taza_1`.

#### No etiquetar las aristas

Una flecha sin relación semántica no explica qué significa.

#### Mezclar clases e instancias

`Taza` y `taza_1` cumplen funciones distintas.

#### Convertir todo en atributos

Las entidades relacionadas deberían conectarse mediante aristas.

#### Convertir todo en vértices

Los valores simples pueden almacenarse como atributos.

#### Ignorar el tiempo

Una relación antigua puede dejar de ser válida.

#### Ignorar la confianza

La percepción puede producir falsos positivos.

#### Aplicar inferencias no válidas

No todas las relaciones son transitivas.

#### No registrar la procedencia

Sin fuente no puede resolverse qué observación es más fiable.

#### No eliminar relaciones incompatibles

Un objeto movido no debe permanecer simultáneamente en su ubicación anterior.

#### Confundir ausencia con falsedad

En un mundo abierto, lo desconocido no es necesariamente falso.

### 4.5.43. Criterios para construir un buen grafo semántico

Un grafo útil debería cumplir:

1. **identidad estable:** cada entidad tiene un identificador persistente;
2. **tipos claros:** objetos, lugares, agentes y clases se distinguen;
3. **relaciones etiquetadas:** cada arista expresa un significado concreto;
4. **dirección consistente:** las relaciones se utilizan siempre con el mismo sentido;
5. **atributos adecuados:** los valores simples no complican innecesariamente el grafo;
6. **procedencia registrada:** cada hecho indica de dónde procede;
7. **tiempo explícito:** puede determinarse si un hecho sigue vigente;
8. **confianza disponible:** las observaciones inciertas se diferencian;
9. **actualización controlada:** se retiran o invalidan hechos antiguos;
10. **reglas justificadas:** las inferencias respetan el significado de las relaciones;
11. **consultas útiles:** el grafo responde preguntas relevantes para el robot;
12. **conexión con el mundo:** las entidades simbólicas se vinculan con poses y observaciones;
13. **separación de responsabilidades:** percepción, conocimiento, planificación y control no se mezclan;
14. **validación estructural:** se detectan duplicados, referencias rotas y contradicciones.

### 4.5.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un grafo semántico?
2. ¿Qué representa una arista etiquetada?
3. ¿Qué es una triple sujeto–predicado–objeto?
4. ¿Qué diferencia existe entre una clase y una instancia?
5. ¿Cuándo conviene utilizar un atributo?
6. ¿Cuándo conviene utilizar una relación?
7. ¿Por qué es importante mantener la identidad persistente?
8. ¿Qué información puede almacenar la confianza?
9. ¿Qué significa la procedencia de un hecho?
10. ¿Por qué deben almacenarse marcas temporales?
11. ¿Qué diferencia existe entre mundo abierto y mundo cerrado?
12. ¿Cómo puede consultarse qué objetos están en una habitación?
13. ¿Qué es una inferencia?
14. ¿Por qué `cerca_de` no debería considerarse transitiva?
15. ¿Cómo se conecta el grafo de conocimiento con la planificación de tareas?
16. ¿Qué aporta un mapa semántico respecto a un mapa exclusivamente métrico?
17. ¿Cómo puede una detección de OpenCV terminar convertida en una entidad?
18. ¿Qué problemas aparecen cuando dos sensores proporcionan hechos contradictorios?

---

### 4.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_grafo_conocimiento_robot.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/05_grafo_conocimiento_robot.py)

El script construye un grafo de conocimiento para un robot doméstico mediante un `nx.MultiDiGraph`.

Se utiliza un multigrafo dirigido porque dos entidades pueden mantener varias relaciones distintas al mismo tiempo. Por ejemplo, el robot puede observar una taza, tener capacidad para agarrarla y, después de ejecutar una acción, sostenerla:

```text
robot_1 ──observa──> taza_1
robot_1 ──puede_agarrar──> taza_1
robot_1 ──sostiene──> taza_1
```

El grafo diferencia cuatro tipos de entidades:

```text
objeto
lugar
agente
clase
```

También diferencia cuatro procedencias lógicas de los hechos:

```text
declarado
observado
inferido
acción
```

Cada relación almacena:

- la etiqueta semántica;
- el tipo de hecho;
- la confianza;
- la fuente;
- el instante;
- si continúa activa;
- la regla que la produjo, cuando se trata de una inferencia;
- las aristas que sirvieron de soporte para esa inferencia.

Las entidades y relaciones iniciales se describen en las estructuras `ENTITIES`, `CLASS_RELATIONS` e `INSTANCE_RELATIONS`. Las funciones siguientes son las responsables de construir, consultar, inferir, actualizar y validar el grafo.

#### Añadir una entidad

`anadir_entidad()` comprueba que cada entidad tenga un identificador válido, que no exista previamente y que su tipo pertenezca al conjunto admitido.

```python
def anadir_entidad(graph, identifier, attributes):
    """Añade una entidad validando su identificador y su tipo."""

    if not isinstance(identifier, str) or not identifier.strip():
        raise ValueError("Cada entidad debe tener un identificador no vacío.")

    if identifier in graph:
        raise ValueError(f"La entidad {identifier} ya existe.")

    entity_type = attributes.get("entity_type")
    valid_types = {
        ENTITY_OBJECT,
        ENTITY_PLACE,
        ENTITY_AGENT,
        ENTITY_CLASS,
    }

    if entity_type not in valid_types:
        raise ValueError(
            f"Tipo desconocido para {identifier}: {entity_type}"
        )

    node_attributes = dict(attributes)
    node_attributes.setdefault("label", identifier)
    graph.add_node(identifier, **node_attributes)
```

Esta validación evita:

- identificadores vacíos;
- entidades duplicadas;
- tipos desconocidos;
- nodos sin una etiqueta visual.

#### Añadir una relación semántica

`anadir_relacion()` añade una arista dirigida con todos sus metadatos.

```python
def anadir_relacion(
    graph,
    origin,
    destination,
    relation,
    *,
    fact_type=FACT_DECLARED,
    confidence=1.0,
    source="conocimiento_inicial",
    timestamp=0,
    active=True,
    rule=None,
    support_edges=None,
):
    """Añade una relación semántica con procedencia y estado explícitos."""

    if origin not in graph or destination not in graph:
        raise ValueError(
            f"La relación {origin}→{destination} referencia una entidad ausente."
        )

    if not relation:
        raise ValueError("Toda relación debe tener una etiqueta semántica.")

    if not 0.0 <= confidence <= 1.0:
        raise ValueError("La confianza debe pertenecer al intervalo [0, 1].")

    key = relation
    suffix = 2

    while graph.has_edge(origin, destination, key=key):
        key = f"{relation}_{suffix}"
        suffix += 1

    graph.add_edge(
        origin,
        destination,
        key=key,
        relation=relation,
        fact_type=fact_type,
        confidence=float(confidence),
        source=source,
        timestamp=timestamp,
        active=bool(active),
        rule=rule,
        support_edges=list(support_edges or []),
    )

    return origin, destination, key
```

La clave de la arista parte del nombre de la relación. Si ya existe otra relación con la misma clave entre las mismas entidades, se crea una nueva clave añadiendo un sufijo.

Esto permite conservar varias relaciones sin sobrescribirlas.

#### Recorrer relaciones mediante patrones

`iterar_relaciones()` permite filtrar las aristas por:

- origen;
- destino;
- nombre de la relación;
- estado activo o inactivo.

```python
def iterar_relaciones(
    graph,
    *,
    origin=None,
    destination=None,
    relation=None,
    active=None,
):
    """Itera sobre relaciones que cumplen un patrón de búsqueda."""

    for u, v, key, data in graph.edges(keys=True, data=True):
        if origin is not None and u != origin:
            continue
        if destination is not None and v != destination:
            continue
        if relation is not None and data.get("relation") != relation:
            continue
        if active is not None and data.get("active", True) != active:
            continue

        yield u, v, key, data
```

Esta función actúa como base común para las consultas y las reglas de inferencia.

#### Comprobar una relación activa

```python
def existe_relacion_activa(graph, origin, destination, relation):
    """Comprueba si existe una relación activa concreta."""

    return any(
        True
        for _ in iterar_relaciones(
            graph,
            origin=origin,
            destination=destination,
            relation=relation,
            active=True,
        )
    )
```

La función devuelve `True` cuando existe al menos una relación activa que coincide con el patrón solicitado.

Se utiliza, entre otras cosas, para evitar inferencias duplicadas.

#### Crear el grafo de conocimiento

`crear_grafo_conocimiento()` crea el `MultiDiGraph`, añade las entidades, incorpora las relaciones entre clases, conecta las instancias con sus clases y registra los hechos de la escena doméstica.

```python
def crear_grafo_conocimiento():
    """Crea el grafo semántico inicial de un robot doméstico."""

    graph = nx.MultiDiGraph()
    graph.graph["name"] = "Conocimiento doméstico del robot"
    graph.graph["current_time"] = 12

    for identifier, attributes in ENTITIES.items():
        anadir_entidad(graph, identifier, attributes)

    for origin, destination, relation in CLASS_RELATIONS:
        anadir_relacion(
            graph,
            origin,
            destination,
            relation,
            fact_type=FACT_DECLARED,
            source="ontologia_domestica",
        )

    for origin, destination, relation in INSTANCE_RELATIONS:
        anadir_relacion(
            graph,
            origin,
            destination,
            relation,
            fact_type=FACT_DECLARED,
            source="registro_de_entidades",
        )

    anadir_relacion(
        graph,
        "robot_1",
        "taza_1",
        "observa",
        fact_type=FACT_OBSERVED,
        confidence=0.94,
        source="camara_frontal",
        timestamp=12,
    )
    anadir_relacion(
        graph,
        "taza_1",
        "mesa_1",
        "encima_de",
        fact_type=FACT_OBSERVED,
        confidence=0.92,
        source="percepcion_3d",
        timestamp=12,
    )
    anadir_relacion(
        graph,
        "mesa_1",
        "cocina",
        "esta_en",
        fact_type=FACT_DECLARED,
        source="mapa_semantico",
        timestamp=1,
    )
    anadir_relacion(
        graph,
        "persona_1",
        "salon",
        "esta_en",
        fact_type=FACT_OBSERVED,
        confidence=0.97,
        source="camara_salon",
        timestamp=11,
    )
    anadir_relacion(
        graph,
        "persona_1",
        "taza_1",
        "quiere",
        fact_type=FACT_DECLARED,
        source="instruccion_usuario",
        timestamp=10,
    )
    anadir_relacion(
        graph,
        "robot_1",
        "taza_1",
        "puede_agarrar",
        fact_type=FACT_DECLARED,
        source="modelo_capacidades",
        timestamp=0,
    )
    anadir_relacion(
        graph,
        "robot_1",
        "persona_1",
        "asiste_a",
        fact_type=FACT_DECLARED,
        source="configuracion_mision",
        timestamp=0,
    )

    return graph
```

Entre los hechos iniciales aparecen:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
taza_1 encima_de mesa_1
mesa_1 esta_en cocina
persona_1 quiere taza_1
robot_1 puede_agarrar taza_1
robot_1 observa taza_1
robot_1 asiste_a persona_1
```

El grafo registra también la procedencia de cada hecho. Por ejemplo:

- la observación de la taza procede de `camara_frontal`;
- la relación espacial con la mesa procede de `percepcion_3d`;
- la ubicación de la mesa procede de `mapa_semantico`;
- el deseo de la persona procede de `instruccion_usuario`;
- la capacidad de agarre procede de `modelo_capacidades`.

#### Validar el grafo semántico

Antes y después de modificar el conocimiento se utiliza `validar_grafo_semantico()`.

```python
def validar_grafo_semantico(graph):
    """Valida la estructura, atributos y procedencia de todo el grafo."""

    if not isinstance(graph, nx.MultiDiGraph):
        raise TypeError("El ejemplo debe utilizar nx.MultiDiGraph.")

    valid_types = {
        ENTITY_OBJECT,
        ENTITY_PLACE,
        ENTITY_AGENT,
        ENTITY_CLASS,
    }
    valid_fact_types = {
        FACT_DECLARED,
        FACT_OBSERVED,
        FACT_INFERRED,
        FACT_ACTION,
    }

    for node, data in graph.nodes(data=True):
        if data.get("entity_type") not in valid_types:
            raise ValueError(f"La entidad {node} tiene un tipo inválido.")
        if not data.get("label"):
            raise ValueError(f"La entidad {node} no tiene etiqueta visual.")

    for u, v, key, data in graph.edges(keys=True, data=True):
        if u not in graph or v not in graph:
            raise ValueError(f"La arista {u}→{v} contiene referencias rotas.")
        if not data.get("relation"):
            raise ValueError(f"La arista {u}→{v} no tiene relación semántica.")
        if data.get("fact_type") not in valid_fact_types:
            raise ValueError(f"Tipo de hecho inválido en {u}→{v}.")
        if not 0.0 <= data.get("confidence", -1.0) <= 1.0:
            raise ValueError(f"Confianza inválida en {u}→{v}.")
        if not isinstance(data.get("active"), bool):
            raise ValueError(f"El estado de {u}→{v} debe ser booleano.")
        if not data.get("source"):
            raise ValueError(f"La relación {u}→{v} no declara procedencia.")

    if not nx.is_weakly_connected(nx.DiGraph(graph)):
        raise ValueError("El grafo semántico debe formar un conjunto conectado.")

    return {
        "entities": graph.number_of_nodes(),
        "relations": graph.number_of_edges(),
        "classes": sum(
            data.get("entity_type") == ENTITY_CLASS
            for _, data in graph.nodes(data=True)
        ),
        "instances": sum(
            data.get("entity_type") != ENTITY_CLASS
            for _, data in graph.nodes(data=True)
        ),
    }
```

La función comprueba:

- que se utiliza un `nx.MultiDiGraph`;
- que todos los nodos tienen un tipo válido;
- que todas las entidades tienen una etiqueta;
- que todas las aristas tienen una relación semántica;
- que el tipo de hecho es conocido;
- que la confianza pertenece al intervalo `[0, 1]`;
- que el estado activo es booleano;
- que cada relación declara su procedencia;
- que el grafo forma un conjunto débilmente conectado.

También calcula:

```text
número de entidades
número de relaciones
número de clases
número de instancias
```

#### Inferir la ubicación de un objeto

La primera regla de inferencia es espacial:

```text
encima_de(X, Y) ∧ esta_en(Y, Z)
→ esta_en(X, Z)
```

La implementa `inferir_ubicaciones()`.

```python
def inferir_ubicaciones(graph):
    """Aplica una regla espacial: encima_de(X,Y) y esta_en(Y,Z)."""

    inferences = []
    above_edges = list(
        iterar_relaciones(graph, relation="encima_de", active=True)
    )

    for x, y, above_key, _ in above_edges:
        for _, z, location_key, _ in iterar_relaciones(
            graph,
            origin=y,
            relation="esta_en",
            active=True,
        ):
            if existe_relacion_activa(graph, x, z, "esta_en"):
                continue

            edge = anadir_relacion(
                graph,
                x,
                z,
                "esta_en",
                fact_type=FACT_INFERRED,
                confidence=0.88,
                source="motor_de_inferencia",
                timestamp=graph.graph["current_time"],
                rule="encima_de(X,Y) ∧ esta_en(Y,Z) → esta_en(X,Z)",
                support_edges=[
                    (x, y, above_key),
                    (y, z, location_key),
                ],
            )
            inferences.append(edge)

    return inferences
```

A partir de:

```text
taza_1 encima_de mesa_1
mesa_1 esta_en cocina
```

se añade:

```text
taza_1 esta_en cocina
```

La nueva relación se marca como `inferido` y conserva las dos aristas que justifican la conclusión.

#### Inferir clases generales

La segunda regla utiliza la jerarquía taxonómica:

```text
es_un(X, A) ∧ subclase_de(A, B)
→ es_un(X, B)
```

```python
def inferir_clases_generales(graph):
    """Infere una clase superior a partir de es_un y subclase_de."""

    inferences = []
    instance_edges = list(
        iterar_relaciones(graph, relation="es_un", active=True)
    )

    for entity, direct_class, instance_key, instance_data in instance_edges:
        if instance_data.get("fact_type") == FACT_INFERRED:
            continue

        for _, general_class, subclass_key, _ in iterar_relaciones(
            graph,
            origin=direct_class,
            relation="subclase_de",
            active=True,
        ):
            if existe_relacion_activa(
                graph,
                entity,
                general_class,
                "es_un",
            ):
                continue

            edge = anadir_relacion(
                graph,
                entity,
                general_class,
                "es_un",
                fact_type=FACT_INFERRED,
                confidence=1.0,
                source="motor_de_inferencia",
                timestamp=graph.graph["current_time"],
                rule="es_un(X,A) ∧ subclase_de(A,B) → es_un(X,B)",
                support_edges=[
                    (entity, direct_class, instance_key),
                    (direct_class, general_class, subclass_key),
                ],
            )
            inferences.append(edge)

    return inferences
```

Por ejemplo:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
```

permite inferir:

```text
taza_1 es_un Recipiente
```

La regla se aplica también a otras instancias y clases del grafo.

#### Obtener los destinos de una relación

```python
def objetivos_de_relacion(graph, origin, relation):
    """Obtiene los destinos activos de una relación desde un origen."""

    return {
        destination
        for _, destination, _, _ in iterar_relaciones(
            graph,
            origin=origin,
            relation=relation,
            active=True,
        )
    }
```

Esta función devuelve el conjunto de entidades conectadas desde un origen mediante una relación activa determinada.

Sirve como operación básica para construir consultas más legibles.

#### Consultar el objeto deseado

```python
def consultar_objeto_deseado(graph, person):
    """Consulta qué objetos quiere una persona."""

    return sorted(objetivos_de_relacion(graph, person, "quiere"))
```

La consulta busca el patrón:

```text
persona ──quiere──> objeto
```

Para `persona_1`, el resultado es:

```text
taza_1
```

#### Consultar objetos deseados y agarrables

```python
def consultar_objetos_deseados_y_agarrables(graph, person, robot):
    """Busca objetos que satisfacen simultáneamente dos relaciones."""

    desired = objetivos_de_relacion(graph, person, "quiere")
    grabbable = objetivos_de_relacion(graph, robot, "puede_agarrar")
    return sorted(desired & grabbable)
```

La función calcula la intersección entre:

```text
objetos que quiere la persona
```

y:

```text
objetos que puede agarrar el robot
```

El patrón consultado es:

```text
persona_1 ──quiere──────────> ?objeto
robot_1   ──puede_agarrar──> ?objeto
```

El resultado común es `taza_1`.

#### Consultar ubicaciones

```python
def consultar_ubicaciones(graph, entity):
    """Devuelve los lugares activos asociados mediante esta_en."""

    return sorted(objetivos_de_relacion(graph, entity, "esta_en"))
```

Esta consulta recupera los destinos activos de la relación `esta_en`.

Antes del agarre, la ubicación de `taza_1` es `cocina` gracias a la inferencia espacial.

#### Consultar quién sostiene un objeto

```python
def consultar_quien_sostiene(graph, object_id):
    """Consulta qué agentes mantienen una relación sostiene activa."""

    holders = {
        origin
        for origin, _, _, _ in iterar_relaciones(
            graph,
            destination=object_id,
            relation="sostiene",
            active=True,
        )
    }
    return sorted(holders)
```

La búsqueda se realiza en sentido inverso:

```text
?agente ──sostiene──> taza_1
```

Después de actualizar el grafo, el resultado es `robot_1`.

#### Proponer un objetivo para el planificador de tareas

`proponer_objetivo_entrega()` combina varias consultas semánticas.

```python
def proponer_objetivo_entrega(graph, person, robot):
    """Propone un objetivo simbólico a partir del conocimiento disponible."""

    candidates = consultar_objetos_deseados_y_agarrables(
        graph,
        person,
        robot,
    )

    if not candidates:
        return None

    object_id = candidates[0]
    object_locations = consultar_ubicaciones(graph, object_id)
    person_locations = consultar_ubicaciones(graph, person)

    if not object_locations or not person_locations:
        return None

    return {
        "action": "entregar",
        "object": object_id,
        "recipient": person,
        "origin": object_locations[0],
        "destination": person_locations[0],
        "text": (
            f"entregar {object_id} a {person} "
            f"({object_locations[0]} → {person_locations[0]})"
        ),
    }
```

Para proponer una entrega deben cumplirse estas condiciones:

1. la persona quiere un objeto;
2. el robot puede agarrarlo;
3. se conoce la ubicación del objeto;
4. se conoce la ubicación de la persona.

El resultado simbólico es:

```text
entregar taza_1 a persona_1 (cocina → salon)
```

Esta función no ejecuta la misión. Produce un objetivo que podría utilizar posteriormente el grafo de tareas estudiado en el apartado 4.4.

#### Desactivar relaciones antiguas

Cuando cambia el mundo, algunos hechos dejan de ser actuales.

```python
def desactivar_relaciones(graph, *, origin, relation, fact_type=None):
    """Desactiva hechos y devuelve sus identificadores."""

    deactivated = []

    for u, v, key, data in iterar_relaciones(
        graph,
        origin=origin,
        relation=relation,
        active=True,
    ):
        if fact_type is not None and data.get("fact_type") != fact_type:
            continue

        data["active"] = False
        data["invalidated_at"] = graph.graph["current_time"]
        deactivated.append((u, v, key))

    return deactivated
```

La función no elimina físicamente las aristas. Las marca como inactivas y almacena el instante en que fueron invalidadas.

De esta forma, el grafo puede conservar conocimiento histórico.

#### Actualizar el conocimiento después del agarre

```python
def actualizar_despues_del_agarre(graph, robot, object_id):
    """Actualiza el mundo cuando el robot pasa a sostener un objeto."""

    graph.graph["current_time"] = 20

    deactivated_support = desactivar_relaciones(
        graph,
        origin=object_id,
        relation="encima_de",
    )
    invalidated_inferences = desactivar_relaciones(
        graph,
        origin=object_id,
        relation="esta_en",
        fact_type=FACT_INFERRED,
    )

    added_edge = anadir_relacion(
        graph,
        robot,
        object_id,
        "sostiene",
        fact_type=FACT_ACTION,
        confidence=1.0,
        source="resultado_accion_agarrar",
        timestamp=graph.graph["current_time"],
    )

    return {
        "deactivated_support": deactivated_support,
        "invalidated_inferences": invalidated_inferences,
        "added_edge": added_edge,
    }
```

Cuando `robot_1` agarra `taza_1`, se realizan tres cambios:

```text
1. se desactiva:
   taza_1 encima_de mesa_1

2. se invalida:
   taza_1 esta_en cocina
   porque era una inferencia apoyada en la relación anterior

3. se añade:
   robot_1 sostiene taza_1
```

La nueva relación se registra como un hecho producido por una acción.

Esta actualización muestra que las inferencias deben revisarse cuando dejan de cumplirse sus premisas.

#### Calcular estadísticas

```python
def obtener_estadisticas(graph):
    """Calcula estadísticas finales separadas por estado y procedencia."""

    edges = list(graph.edges(keys=True, data=True))

    def count_fact(fact_type):
        return sum(
            data.get("fact_type") == fact_type
            for _, _, _, data in edges
        )

    active_count = sum(
        data.get("active", True)
        for _, _, _, data in edges
    )

    return {
        "entities": graph.number_of_nodes(),
        "relations_total": graph.number_of_edges(),
        "relations_active": active_count,
        "relations_inactive": graph.number_of_edges() - active_count,
        "observed": count_fact(FACT_OBSERVED),
        "declared": count_fact(FACT_DECLARED),
        "inferred": count_fact(FACT_INFERRED),
        "actions": count_fact(FACT_ACTION),
    }
```

La función separa las relaciones según su estado y procedencia lógica:

```text
relaciones totales
relaciones activas
relaciones inactivas
hechos observados
hechos declarados
hechos inferidos
hechos producidos por acciones
```

Los resultados finales de la demostración son:

| Resultado | Valor |
|---|---:|
| Entidades | 15 |
| Clases | 9 |
| Instancias | 6 |
| Relaciones totales | 25 |
| Relaciones activas | 23 |
| Relaciones históricas | 2 |
| Hechos inferidos | 5 |
| Objeto deseado | `taza_1` |
| Objeto deseado y agarrable | `taza_1` |
| Ubicación antes del agarre | `cocina` |
| Objetivo candidato | `entregar taza_1 a persona_1` |
| Agente que sostiene la taza al final | `robot_1` |

#### Validar las consultas y la actualización

```python
def validar_resultados(
    graph,
    desired,
    desired_and_grabbable,
    locations_before_grab,
    goal,
    update_result,
    holders,
):
    """Comprueba que consultas, inferencias y actualización sean coherentes."""

    if desired != ["taza_1"]:
        raise ValueError("persona_1 debe querer exactamente taza_1.")

    if desired_and_grabbable != ["taza_1"]:
        raise ValueError("taza_1 debe ser deseada y agarrable.")

    if locations_before_grab != ["cocina"]:
        raise ValueError("La ubicación inferida inicial debe ser cocina.")

    if goal is None or goal["object"] != "taza_1":
        raise ValueError("Debe proponerse la entrega de taza_1.")

    if not update_result["deactivated_support"]:
        raise ValueError("El agarre debe desactivar la relación encima_de.")

    if not update_result["invalidated_inferences"]:
        raise ValueError("Debe invalidarse la ubicación espacial inferida.")

    if holders != ["robot_1"]:
        raise ValueError("robot_1 debe sostener taza_1 al final.")

    if existe_relacion_activa(graph, "taza_1", "mesa_1", "encima_de"):
        raise ValueError("taza_1 ya no puede seguir encima de mesa_1.")

    if not existe_relacion_activa(graph, "robot_1", "taza_1", "sostiene"):
        raise ValueError("Debe existir la relación activa sostiene.")

    if not existe_relacion_activa(graph, "taza_1", "Recipiente", "es_un"):
        raise ValueError("Debe mantenerse la inferencia taxonómica.")
```

La validación final comprueba que:

- `persona_1` quiere exactamente `taza_1`;
- `taza_1` es deseada y agarrable;
- la ubicación inferida inicial es `cocina`;
- se propone la entrega de la taza;
- el agarre desactiva `encima_de`;
- la ubicación inferida deja de estar activa;
- `robot_1` sostiene la taza;
- la taza ya no sigue sobre la mesa;
- la inferencia taxonómica `taza_1 es_un Recipiente` continúa siendo válida.

---

### 4.5.46. Resultado visual

![Grafo de conocimiento de un robot doméstico](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/05_grafo_conocimiento_robot.png)

La imagen muestra el estado final del grafo de conocimiento después de que el robot haya agarrado la taza.

La visualización se divide en tres zonas principales.

#### Conocimiento de la escena

En este panel aparecen las entidades concretas del entorno:

```text
robot_1
persona_1
taza_1
mesa_1
cocina
salón
```

Las aristas representan relaciones como:

```text
observa
puede_agarrar
sostiene
quiere
asiste_a
esta_en
encima_de
```

La relación `robot_1 sostiene taza_1` representa el estado actual.

La relación `taza_1 encima_de mesa_1` se conserva como conocimiento histórico, pero aparece inactiva porque dejó de ser cierta después del agarre.

#### Clases e instancias

El panel taxonómico muestra la diferencia entre entidades concretas y clases generales.

Por ejemplo:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
Recipiente subclase_de Objeto
```

También se representa la inferencia:

```text
taza_1 es_un Recipiente
```

Los hechos inferidos se distinguen visualmente de las relaciones declaradas u observadas.

#### Consultas, inferencias y actualización

El panel informativo resume:

- las consultas realizadas;
- las respuestas obtenidas;
- las reglas de inferencia utilizadas;
- el objetivo candidato de entrega;
- la modificación producida por el agarre;
- el número de entidades y relaciones;
- las relaciones activas e históricas.

La imagen permite observar el ciclo completo del conocimiento:

```text
observación
→ representación semántica
→ consulta
→ inferencia
→ selección de un objetivo
→ acción
→ actualización del grafo
```

No se incluye un apartado de vídeo, ya que en este ejemplo la imagen estática permite mostrar simultáneamente la escena, la ontología, las consultas y el estado final del conocimiento.

---

### 4.5.47. Resumen rápido

- Un grafo semántico representa entidades y relaciones con significado.
- Los vértices pueden ser objetos, lugares, agentes, clases o conceptos.
- Las aristas dirigidas y etiquetadas expresan relaciones.
- Una relación puede escribirse como una triple sujeto–predicado–objeto.
- Las clases describen categorías y las instancias representan entidades concretas.
- Los atributos almacenan valores simples.
- Las aristas conectan entidades relevantes.
- La percepción crea observaciones que deben asociarse con identidades persistentes.
- La confianza, la procedencia y el tiempo ayudan a interpretar los hechos.
- El grafo debe actualizarse cuando cambia el entorno.
- Las consultas buscan entidades, relaciones y patrones.
- Las inferencias generan hechos derivados mediante reglas.
- No todas las relaciones son transitivas.
- El grafo de conocimiento aporta información al planificador de tareas.
- Los mapas semánticos combinan geometría, topología y significado.
- OpenCV y otros sistemas de percepción pueden alimentar el grafo.
- ROS 2 puede conectar percepción, conocimiento, planificación y ejecución.

---

### 4.5.48. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar entidades como vértices y relaciones como aristas |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce grafos dirigidos, etiquetados, ponderados y multigrafos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Ayuda a interpretar caminos semánticos, vecindades y componentes |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar atributos, etiquetas, diccionarios y listas de adyacencia |
| [3.1. BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31-búsqueda-en-anchura-bfs) | Puede utilizarse para explorar entidades cercanas o relaciones por niveles |
| [3.2. DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#32-búsqueda-en-profundidad-dfs) | Permite recorrer cadenas semánticas y analizar subgrafos |
| [3.9. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-centralidad-pagerank-y-detección-de-comunidades) | Permite identificar entidades importantes, grupos y relaciones estructurales |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica) | Sitúa los grafos semánticos dentro de las representaciones robóticas |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Un lugar obtenido mediante una consulta semántica puede convertirse en objetivo de navegación |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Las relaciones `puede_agarrar` o `alcanzable` pueden depender de la geometría y las colisiones |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-para-planificación-de-tareas) | El planificador utiliza el conocimiento para seleccionar acciones, objetos y lugares |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#61-introducción-a-slam) | Los mapas semánticos pueden asociar conocimiento a poses y elementos del mapa |
| [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#71-librerías-y-herramientas-de-optimización-de-grafos) | Presenta herramientas para construir, consultar, visualizar y optimizar grafos |

---

### 4.5.49. Siguiente lectura recomendada

Después de estudiar cómo un robot representa objetos, lugares, personas y relaciones semánticas, las siguientes lecturas recomendadas son:

1. [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#51-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo pasar de relaciones descriptivas a restricciones matemáticas entre variables.

2. [5.2. Optimización en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#52-optimización-en-grafos)  
   Para estudiar cómo ajustar variables del grafo cuando las observaciones contienen ruido o contradicciones.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#61-introducción-a-slam)  
   Para conectar el conocimiento semántico con mapas, poses, landmarks y observaciones.

4. [6.2. Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#62-graph-slam)  
   Para analizar cómo las poses y restricciones geométricas se representan y optimizan mediante grafos.

> **Idea de continuidad:**  
> Los apartados 4.1–4.5 han mostrado grafos que representan navegación, movimiento, tareas y conocimiento. El siguiente bloque estudia grafos cuyas aristas no solo describen relaciones, sino que introducen restricciones matemáticas que deben satisfacerse u optimizarse.

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

Hasta ahora, los grafos se han utilizado principalmente para representar:

- conexiones entre elementos;
- caminos posibles;
- dependencias entre tareas;
- configuraciones de un robot;
- objetos, lugares y relaciones semánticas.

En los apartados anteriores, una arista podía significar:

```text
dos lugares están conectados
una tarea depende de otra
dos configuraciones pueden enlazarse
un objeto está encima de una mesa
```

En los problemas de estimación y optimización aparece una interpretación nueva:

> Una arista puede expresar una ecuación o una restricción que relaciona las variables almacenadas en sus vértices.

Esta idea es fundamental en:

- Graph SLAM;
- Pose Graph SLAM;
- fusión sensorial;
- calibración;
- estimación de trayectorias;
- reconstrucción 3D;
- ajuste de mapas;
- optimización de poses;
- sistemas multi-robot.

Un robot recibe medidas ruidosas y, en general, incompatibles entre sí. La optimización busca los valores de las variables que hacen que el conjunto completo de restricciones sea lo más coherente posible.

```text
Variables desconocidas
        +
Mediciones entre variables
        +
Incertidumbre de cada medición
        ↓
Función de error global
        ↓
Optimización
        ↓
Estimación más coherente
```

La transición conceptual de este bloque es:

```text
Grafo como estructura de conexiones
        ↓
Grafo como sistema de restricciones
        ↓
Grafo como función matemática
        ↓
Grafo optimizado
```

---

<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

En un grafo convencional, una arista indica que dos vértices están relacionados.

En un grafo de restricciones, una arista contiene además información matemática sobre **cómo deberían relacionarse** las variables asociadas a esos vértices.

Por ejemplo, dos poses de un robot pueden estar conectadas mediante una medición odométrica:

```text
x₀ ──z₀₁──> x₁
```

donde:

- \(x_0\) es la primera pose;
- \(x_1\) es la segunda pose;
- \(z_{01}\) es la transformación relativa medida entre ambas.

La arista no se limita a afirmar que las poses están conectadas. Expresa algo parecido a:

```text
Según el sensor, x₁ debería encontrarse a cierta distancia
y orientación respecto a x₀.
```

Si la relación actual entre \(x_0\) y \(x_1\) no coincide con la medición, aparece un error o **residuo**.

```mermaid
flowchart LR
    A["Grafo normal"]
    B["Vértices conectados"]
    C["Grafo de restricciones"]
    D["Variables desconocidas"]
    E["Mediciones"]
    F["Error o residuo"]
    G["Optimización"]
    H["Graph SLAM"]

    A --> B
    B --> C
    C --> D
    C --> E
    D --> F
    E --> F
    F --> G
    G --> H

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-introducción-a-los-grafos"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam"
```

### 5.1.1. Idea central

La idea principal puede resumirse así:

```text
En un grafo normal:
arista = existe una relación

En un grafo de restricciones:
arista = existe una relación matemática que debería cumplirse
```

Supongamos dos poses unidimensionales:

```text
x₀ = 2 m
x₁ = 6.4 m
```

La relación actual es:

```text
x₁ - x₀ = 4.4 m
```

Sin embargo, la odometría afirma que el robot se desplazó:

```text
z₀₁ = 4.0 m
```

La restricción no se cumple exactamente.

El error es:

$$
e_{01}=(x_1-x_0)-z_{01}
$$

Por tanto:

$$
e_{01}=4.4-4.0=0.4\text{ m}
$$

La optimización deberá modificar las variables para reducir ese error, teniendo en cuenta el resto de las restricciones del grafo.

### 5.1.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir un grafo normal de un grafo de restricciones;
2. interpretar los vértices como variables desconocidas;
3. interpretar una arista como una medición o factor;
4. diferenciar medición y predicción;
5. calcular un residuo sencillo;
6. comprender por qué las mediciones no suelen cumplirse exactamente;
7. representar incertidumbre mediante covarianza o información;
8. interpretar un error ponderado;
9. comprender por qué es necesario fijar una referencia;
10. distinguir restricciones de odometría, observación y prior;
11. reconocer la relación con Pose Graph SLAM;
12. entender cómo los errores locales forman un coste global.

### 5.1.3. Qué cambia respecto a un grafo convencional

En un grafo convencional puede bastar con almacenar:

```python
grafo.add_edge("A", "B")
```

La arista expresa conectividad.

En un grafo de restricciones, la arista necesita información adicional:

```text
medición
modelo
incertidumbre
función de error
```

Conceptualmente:

```python
grafo.add_edge(
    "x0",
    "x1",
    medicion=...,
    informacion=...,
)
```

La arista permite evaluar si los valores actuales de `x0` y `x1` son coherentes con la medición.

### 5.1.4. Variables en los vértices

Cada vértice representa una variable que se desea estimar.

En Pose Graph SLAM, una variable suele ser una pose:

$$
x_i =
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix}
$$

donde:

- \(x_i\) es la coordenada horizontal;
- \(y_i\) es la coordenada vertical;
- \(\theta_i\) es la orientación.

En otros problemas, los vértices pueden representar:

- puntos 3D;
- landmarks;
- parámetros de calibración;
- velocidades;
- sesgos de sensores;
- estados dinámicos;
- transformaciones entre sensores;
- posiciones de varios robots.

El grafo no obliga a que todos los vértices tengan el mismo tipo de variable.

### 5.1.5. Mediciones en las aristas

Una arista representa información que relaciona dos o más variables.

Para dos poses:

```text
xᵢ ──zᵢⱼ──> xⱼ
```

la medición \(z_{ij}\) describe cómo el sensor cree que se encuentra \(x_j\) respecto a \(x_i\).

En dos dimensiones puede incluir:

$$
z_{ij} =
\begin{bmatrix}
\Delta x_{ij}\\
\Delta y_{ij}\\
\Delta \theta_{ij}
\end{bmatrix}
$$

Esta medición puede proceder de:

- odometría de ruedas;
- lidar;
- cámara;
- IMU;
- GPS;
- escáner láser;
- reconocimiento de lugares;
- alineamiento de nubes de puntos;
- otro robot.

### 5.1.6. Conexión frente a restricción

Consideremos la arista:

```text
x₀ ───── x₁
```

Como conexión, solo indica:

> Las poses están relacionadas.

Como restricción, indica:

> La transformación de \(x_0\) a \(x_1\) debería ser aproximadamente igual a la medición \(z_{01}\).

Esta segunda interpretación permite formular una pregunta matemática:

```text
¿En qué medida incumplen las poses actuales la medición?
```

La respuesta será el error de la arista.

### 5.1.7. Estado actual y medición

Deben distinguirse dos fuentes de información.

#### Estado actual

Son los valores que el optimizador asigna actualmente a las variables:

```text
x₀ actual
x₁ actual
```

#### Medición

Es la relación observada por un sensor:

```text
z₀₁ medida
```

A partir del estado actual se calcula una relación predicha:

```text
h(x₀, x₁)
```

Después se compara con la medición:

```text
medición: z₀₁
predicción: h(x₀, x₁)
```

La diferencia produce el residuo.

### 5.1.8. Función de predicción

La función \(h\) expresa qué medición debería observarse si las variables actuales fueran correctas.

$$
\hat z_{ij}=h(x_i,x_j)
$$

El símbolo \(\hat z_{ij}\) representa la medición predicha.

En el caso unidimensional:

$$
h(x_i,x_j)=x_j-x_i
$$

Por ejemplo:

$$
x_i=2,\qquad x_j=6.4
$$

entonces:

$$
\hat z_{ij}=6.4-2=4.4
$$

Si el sensor midió \(4.0\), existe una discrepancia de \(0.4\).

### 5.1.9. Medición observada y medición predicha

La comparación central es:

| Elemento | Significado |
|---|---|
| \(z_{ij}\) | Medición proporcionada por el sensor |
| \(\hat z_{ij}\) | Medición predicha a partir del estado actual |
| \(e_{ij}\) | Diferencia entre ambas |

En forma conceptual:

$$
e_{ij}=\hat z_{ij}-z_{ij}
$$

o:

$$
e_{ij}=h(x_i,x_j)-z_{ij}
$$

En poses 2D no siempre puede utilizarse una resta directa, porque las orientaciones y transformaciones requieren operaciones geométricas adecuadas.

### 5.1.10. Error o residuo

El residuo indica cuánto incumple una arista su restricción.

```text
residuo pequeño
→ las variables son compatibles con la medición

residuo grande
→ las variables y la medición son poco compatibles
```

Para una medida escalar:

$$
e_{ij}=h(x_i,x_j)-z_{ij}
$$

Para una pose 2D, el residuo puede contener tres componentes:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

Esto permite distinguir:

- error horizontal;
- error vertical;
- error angular.

### 5.1.11. Ejemplo unidimensional completo

Supongamos:

$$
x_0=1.0\text{ m}
$$

$$
x_1=4.7\text{ m}
$$

La medición relativa es:

$$
z_{01}=3.5\text{ m}
$$

La predicción es:

$$
\hat z_{01}=x_1-x_0=4.7-1.0=3.7\text{ m}
$$

El residuo es:

$$
e_{01}=3.7-3.5=0.2\text{ m}
$$

El error cuadrático es:

$$
e_{01}^2=0.04\text{ m}^2
$$

Si solo existiera esta restricción, muchas parejas de valores podrían satisfacerla:

```text
x₀ = 0.0, x₁ = 3.5
x₀ = 1.0, x₁ = 4.5
x₀ = 8.0, x₁ = 11.5
```

Por ello es necesario fijar una referencia.

### 5.1.12. Dos poses en el plano

En dos dimensiones, cada pose puede representarse como:

$$
x_i=(p_i,\theta_i)
$$

con:

$$
p_i=
\begin{bmatrix}
x_i\\
y_i
\end{bmatrix}
$$

Supongamos:

```text
Pose 0:
x₀ = (1.0, 1.0, 0°)

Pose 1 actual:
x₁ = (4.2, 2.0, 18°)

Medición:
z₀₁ = (3.0, 0.5, 10°)
```

La transformación actual entre las poses no coincide exactamente con la medición.

La figura futura deberá mostrar simultáneamente:

- la pose inicial;
- la pose final actual;
- la relación relativa medida;
- la relación relativa predicha;
- el vector de error.

### 5.1.13. Sistemas de referencia

Una medición relativa suele expresarse en el sistema de referencia de la pose de origen.

Por ejemplo:

```text
z₀₁ = avanzar 3 m
       desplazarse 0.5 m a la izquierda
       girar 10°
```

Esto no equivale necesariamente a sumar directamente esos valores en el sistema global.

La orientación de \(x_0\) determina cómo deben rotarse los desplazamientos relativos antes de expresarlos en coordenadas globales.

### 5.1.14. Composición de transformaciones

La operación conceptual:

$$
x_j=x_i\oplus z_{ij}
$$

significa:

> Componer la pose \(x_i\) con la transformación relativa \(z_{ij}\).

El operador \(\oplus\) incluye:

- rotación del desplazamiento;
- suma de traslaciones;
- suma normalizada de orientaciones.

Para poses 2D:

$$
x_i=
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix},
\qquad
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta \theta
\end{bmatrix}
$$

la composición puede escribirse como:

$$
x_i\oplus z_{ij}=
\begin{bmatrix}
x_i+\cos\theta_i\Delta x-\sin\theta_i\Delta y\\
y_i+\sin\theta_i\Delta x+\cos\theta_i\Delta y\\
\theta_i+\Delta\theta
\end{bmatrix}
$$

La orientación final debe normalizarse.

### 5.1.15. Inversa de una pose

La pose inversa permite cambiar el sentido de una transformación.

Conceptualmente:

$$
x_i^{-1}
$$

representa la transformación que lleva desde el sistema global hasta el sistema asociado a \(x_i\).

La relación predicha entre dos poses puede obtenerse mediante:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Esta operación responde:

> Según las poses actuales, ¿dónde se encuentra \(x_j\) visto desde \(x_i\)?

### 5.1.16. Restricción relativa en SE(2)

Las poses planas pertenecen al grupo de transformaciones rígidas \(SE(2)\).

Sin entrar todavía en toda su teoría, una pose combina:

- una traslación 2D;
- una rotación.

La predicción relativa es:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

y el error compara la predicción con la medición:

$$
e_{ij}=z_{ij}^{-1}\oplus\hat z_{ij}
$$

El resultado vuelve a expresarse como un vector de error:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

### 5.1.17. Normalización del error angular

Los ángulos son periódicos:

```text
180° y -180° representan la misma orientación
359° y -1° están muy cerca
```

Una resta directa puede producir un error incorrecto.

Ejemplo:

```text
ángulo predicho = 179°
ángulo medido = -179°
resta directa = 358°
error real = -2°
```

Por ello el error angular debe normalizarse, por ejemplo, al intervalo:

$$
[-\pi,\pi)
$$

### 5.1.18. Por qué las restricciones no se cumplen exactamente

Las mediciones contienen ruido debido a:

- deslizamiento de ruedas;
- resolución limitada;
- vibraciones;
- iluminación;
- errores de calibración;
- asociación incorrecta de datos;
- aproximaciones del modelo;
- integración acumulada;
- objetos dinámicos;
- latencia;
- cuantización.

Si todas las restricciones fueran exactas y compatibles, no sería necesaria una optimización estadística.

En un sistema real es normal que varias aristas propongan relaciones ligeramente diferentes.

### 5.1.19. De error vectorial a coste escalar

Un optimizador necesita comparar soluciones mediante un valor escalar.

Una opción sencilla es utilizar el error cuadrático:

$$
\|e_{ij}\|^2=e_{ij}^{T}e_{ij}
$$

Para:

$$
e_{ij}=
\begin{bmatrix}
0.2\\
-0.1\\
0.05
\end{bmatrix}
$$

se obtiene:

$$
\|e_{ij}\|^2=0.2^2+(-0.1)^2+0.05^2
$$

Sin embargo, no todas las componentes tienen la misma unidad ni la misma fiabilidad. Por eso se introduce una ponderación.

### 5.1.20. Incertidumbre de una medición

Una medición no debería interpretarse sin conocer su incertidumbre.

Por ejemplo:

```text
Sensor A:
desplazamiento = 2.0 m
incertidumbre = pequeña

Sensor B:
desplazamiento = 2.2 m
incertidumbre = grande
```

Aunque las medidas difieran, la primera debería influir más en la solución.

La incertidumbre puede representarse mediante una matriz de covarianza:

$$
\Sigma_{ij}
$$

En una pose 2D, esta matriz puede describir incertidumbre en:

- \(\Delta x\);
- \(\Delta y\);
- \(\Delta\theta\);
- correlaciones entre componentes.

### 5.1.21. Matriz de covarianza

Una matriz diagonal sencilla puede ser:

$$
\Sigma_{ij}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

Valores pequeños indican gran precisión.

Valores grandes indican mayor incertidumbre.

Las componentes fuera de la diagonal permiten expresar correlaciones, por ejemplo, que el error longitudinal y el angular no sean independientes.

### 5.1.22. Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{ij}=\Sigma_{ij}^{-1}
$$

La interpretación se invierte:

```text
covarianza pequeña
→ información grande
→ restricción fuerte

covarianza grande
→ información pequeña
→ restricción débil
```

En bibliotecas de optimización es frecuente almacenar la matriz de información directamente en la arista.

### 5.1.23. Error ponderado

El coste de una restricción puede escribirse como:

$$
E_{ij}=e_{ij}^{T}\Omega_{ij}e_{ij}
$$

Esta expresión tiene tres elementos:

1. \(e_{ij}\): incumplimiento de la restricción;
2. \(\Omega_{ij}\): confianza asignada a cada dirección;
3. \(E_{ij}\): coste escalar de la arista.

Una misma discrepancia produce un coste mayor si la medición se considera muy precisa.

### 5.1.24. Ejemplo de ponderación

Supongamos un error escalar:

$$
e=0.2
$$

#### Medición precisa

$$
\sigma^2=0.01,
\qquad
\Omega=100
$$

$$
E=e^2\Omega=0.2^2\cdot100=4
$$

#### Medición poco precisa

$$
\sigma^2=1,
\qquad
\Omega=1
$$

$$
E=0.2^2\cdot1=0.04
$$

La discrepancia geométrica es la misma, pero el optimizador penaliza mucho más el incumplimiento de la medida precisa.

### 5.1.25. Restricción de odometría

Una restricción de odometría conecta poses consecutivas:

```text
x₀ → x₁ → x₂ → x₃
```

Cada arista almacena el movimiento estimado entre dos instantes.

Estas restricciones suelen ser:

- abundantes;
- locales;
- relativamente precisas a corto plazo;
- propensas a acumular deriva.

La odometría construye una trayectoria inicial, pero no suele ser suficiente para mantener consistencia global.

### 5.1.26. Restricción de cierre de ciclo

Un cierre de ciclo conecta poses alejadas temporalmente que corresponden a un mismo lugar:

```text
x₀ → x₁ → x₂ → x₃ → x₄
 ↑                    │
 └──── cierre ────────┘
```

La arista indica que el robot ha regresado a una zona conocida.

Si la odometría ha acumulado deriva, la pose actual puede no coincidir con la anterior. El cierre de ciclo introduce una restricción que obliga a repartir la corrección por la trayectoria.

### 5.1.27. Restricción de observación de landmark

En un modelo con landmarks pueden aparecer dos tipos de vértices:

```text
xᵢ = pose del robot
lⱼ = landmark
```

Una observación conecta ambos:

```text
xᵢ ──zᵢⱼ──> lⱼ
```

La restricción expresa la posición relativa del landmark vista desde la pose.

Varias observaciones del mismo landmark relacionan diferentes poses y ayudan a corregir la trayectoria.

### 5.1.28. Restricción prior

Un prior fija o favorece un valor absoluto:

```text
prior ──> x₀
```

Puede escribirse como:

$$
e_0=x_0-\bar x_0
$$

donde \(\bar x_0\) es la pose de referencia.

En Pose Graph SLAM suele fijarse la primera pose:

```text
x₀ = (0, 0, 0)
```

Esto elimina la libertad de trasladar o rotar todo el grafo sin cambiar las relaciones internas.

### 5.1.29. Libertad gauge

Si el grafo solo contiene relaciones relativas, todas las poses pueden trasladarse conjuntamente sin modificar los residuos.

Por ejemplo:

```text
Solución A:
x₀ = 0
x₁ = 2
x₂ = 5

Solución B:
x₀ = 100
x₁ = 102
x₂ = 105
```

Las diferencias relativas son idénticas.

En 2D también puede rotarse todo el conjunto.

Esta ambigüedad se denomina libertad de gauge. Para obtener una solución única debe fijarse una referencia o añadir un prior.

### 5.1.30. Consistencia local y global

Una arista evalúa consistencia local entre las variables que conecta.

El conjunto de todas las aristas determina la consistencia global.

Puede ocurrir que:

- cada medición consecutiva parezca razonable;
- la trayectoria completa no cierre correctamente;
- un cierre de ciclo revele el error acumulado.

La optimización no corrige una única arista aislada. Ajusta muchas variables para reducir el coste total.

### 5.1.31. Del residuo local al coste global

Si el grafo contiene varias restricciones, el coste total es:

$$
F(x)=\sum_{(i,j)\in E}
e_{ij}(x_i,x_j)^T
\Omega_{ij}
e_{ij}(x_i,x_j)
$$

donde:

- \(x\) representa todas las variables;
- \(E\) es el conjunto de aristas;
- cada arista aporta un término;
- la optimización busca minimizar \(F(x)\).

Conceptualmente:

```text
coste global
=
error de odometría 0→1
+
error de odometría 1→2
+
error de observación
+
error de cierre de ciclo
+
error del prior
```

### 5.1.32. Compromiso entre restricciones

Dos restricciones pueden proponer valores incompatibles.

Ejemplo:

```text
Odometría:
x₂ debería estar en 4.2 m

Cierre de ciclo:
x₂ debería estar en 4.0 m
```

La solución depende de:

- la incertidumbre de la odometría;
- la incertidumbre del cierre;
- las demás restricciones;
- la estructura completa del grafo.

El optimizador busca un compromiso ponderado, no decide simplemente que una medida es correcta y la otra incorrecta.

### 5.1.33. Redistribución del error

Supongamos una cadena de poses cuya odometría acumula un error de un metro.

Sin cierre de ciclo:

```text
el error permanece acumulado al final
```

Con cierre de ciclo:

```text
el error se reparte entre varias poses
```

La trayectoria puede deformarse ligeramente en muchos puntos para cumplir mejor el conjunto completo de restricciones.

Esta redistribución es una de las ideas visuales más importantes de Graph SLAM.

### 5.1.34. Grafo de variables y factores

En algunos textos se utiliza un **factor graph**.

En él se distinguen:

- nodos de variable;
- nodos de factor.

```text
x₀ ── f₀₁ ── x₁
```

El factor \(f_{01}\) representa la restricción o función de coste.

Un pose graph suele dibujar la medición directamente como una arista. Ambas representaciones expresan la misma idea fundamental:

> El coste global se descompone en términos locales que dependen de grupos pequeños de variables.

### 5.1.35. Aridad de una restricción

Una restricción puede depender de distinto número de variables.

#### Unaria

Depende de una variable:

```text
prior sobre x₀
```

#### Binaria

Depende de dos variables:

```text
odometría entre xᵢ y xⱼ
```

#### De mayor aridad

Puede depender de tres o más variables:

```text
restricción de calibración
modelo dinámico complejo
factor inercial
```

En un grafo de factores, esta aridad se representa de forma explícita mediante las conexiones del factor.

### 5.1.36. De medición a función

Una medida por sí sola no basta. También se necesita un modelo que explique cómo se relaciona con las variables.

La arista contiene conceptualmente:

```text
zᵢⱼ       medición
h(xᵢ,xⱼ)  predicción
eᵢⱼ       residuo
Ωᵢⱼ       información
```

El término de coste es:

$$
E_{ij}(x_i,x_j)=e_{ij}^T\Omega_{ij}e_{ij}
$$

Por ello una arista de optimización puede interpretarse como una pequeña función matemática conectada a sus variables.

### 5.1.37. Solución inicial

Los métodos iterativos necesitan una estimación inicial.

En Pose Graph SLAM suele obtenerse integrando la odometría:

```text
x₀ conocido
x₁ = x₀ ⊕ z₀₁
x₂ = x₁ ⊕ z₁₂
x₃ = x₂ ⊕ z₂₃
```

Esta trayectoria inicial puede contener deriva, pero proporciona un punto desde el que comenzar la optimización.

Una mala inicialización puede:

- ralentizar la convergencia;
- conducir a una solución local incorrecta;
- hacer que el problema diverja;
- dificultar la asociación de datos.

### 5.1.38. Linealización

Las restricciones de poses suelen ser no lineales debido a las rotaciones.

Para optimizarlas se aproximan localmente mediante una expansión de primer orden:

$$
e(x+\Delta x)\approx e(x)+J\Delta x
$$

donde \(J\) es el jacobiano.

La linealización permite convertir temporalmente el problema en un sistema lineal que calcula una corrección \(\Delta x\).

Después:

```text
se actualizan las poses
se vuelven a calcular los errores
se repite el proceso
```

Este apartado solo introduce la idea. Los siguientes apartados desarrollarán la optimización con más detalle.

### 5.1.39. Jacobianos como sensibilidad

Un jacobiano indica cómo cambia el error cuando cambia una variable.

Para una restricción entre \(x_i\) y \(x_j\):

$$
J_i=\frac{\partial e_{ij}}{\partial x_i}
$$

$$
J_j=\frac{\partial e_{ij}}{\partial x_j}
$$

Interpretación:

```text
Si modifico ligeramente xᵢ,
¿cuánto cambia el error?

Si modifico ligeramente xⱼ,
¿cuánto cambia el error?
```

La estructura dispersa de estos jacobianos está relacionada directamente con la estructura del grafo.

### 5.1.40. Estructura dispersa

Cada restricción solo depende de unas pocas variables.

Por ejemplo, una arista binaria conecta únicamente:

```text
xᵢ y xⱼ
```

Por tanto, su jacobiano solo afecta a los bloques correspondientes a esas variables.

En un grafo grande, la matriz global contiene muchos ceros.

Esta dispersidad permite resolver problemas con miles o millones de variables de forma mucho más eficiente que si todas estuvieran relacionadas con todas.

### 5.1.41. Restricciones incorrectas

No todas las mediciones son válidas.

Un falso cierre de ciclo puede afirmar que dos lugares diferentes son el mismo.

Esto introduce una restricción incorrecta que puede deformar gravemente todo el mapa.

Las causas incluyen:

- percepción ambigua;
- objetos repetidos;
- asociaciones incorrectas;
- fallos del sensor;
- entornos simétricos;
- datos dinámicos.

Más adelante pueden utilizarse:

- funciones de pérdida robustas;
- comprobaciones geométricas;
- selección de inliers;
- conmutadores;
- rechazo de outliers.

### 5.1.42. Errores comunes

#### Tratar la arista solo como una línea

En optimización, la arista contiene una función, una medición y una incertidumbre.

#### Confundir pose global y medición relativa

La medición \(z_{ij}\) se expresa normalmente respecto a una pose, no directamente en el sistema global.

#### Restar poses sin considerar rotaciones

Las poses deben componerse e invertirse correctamente.

#### Ignorar la normalización angular

Una diferencia cercana a \(2\pi\) puede representar un error angular muy pequeño.

#### Usar todas las medidas con el mismo peso

Las incertidumbres pueden ser muy diferentes.

#### No fijar una referencia

El problema tendrá libertad gauge y la solución no será única.

#### Creer que optimizar significa cumplir todas las aristas exactamente

Con ruido e incompatibilidades, el objetivo es reducir el error total ponderado.

#### Confundir residuo con error físico absoluto

El residuo mide incompatibilidad con el modelo y la medición, no necesariamente la distancia real al valor verdadero.

#### No revisar restricciones incorrectas

Una arista errónea puede afectar a muchas variables.

### 5.1.43. Criterios para construir un buen grafo de restricciones

Un modelo correcto debería definir:

1. **variables claras:** se conoce qué representa cada vértice;
2. **mediciones explícitas:** cada arista almacena una observación concreta;
3. **dirección coherente:** se sabe si la medida expresa \(i\rightarrow j\) o \(j\rightarrow i\);
4. **sistemas de referencia documentados:** cada transformación tiene un frame;
5. **función de predicción:** se conoce cómo obtener \(\hat z\);
6. **residuo adecuado:** respeta la geometría de las variables;
7. **ángulos normalizados:** se evita la discontinuidad;
8. **incertidumbre válida:** cada medición tiene covarianza o información;
9. **prior o referencia:** se elimina la libertad gauge;
10. **inicialización razonable:** las variables comienzan cerca de una solución útil;
11. **validación de mediciones:** se detectan restricciones incompatibles;
12. **unidades coherentes:** traslación y rotación se ponderan correctamente;
13. **trazabilidad:** puede identificarse el sensor que produjo cada arista;
14. **comprobaciones numéricas:** las matrices son finitas y consistentes.

### 5.1.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un pose graph?
2. ¿Qué información añade una arista de restricción respecto a una arista normal?
3. ¿Qué diferencia existe entre \(z_{ij}\) y \(\hat z_{ij}\)?
4. ¿Qué representa el residuo \(e_{ij}\)?
5. ¿Cómo se calcula una predicción relativa en una dimensión?
6. ¿Por qué no siempre puede utilizarse una resta directa entre poses 2D?
7. ¿Qué función tiene el operador \(\oplus\)?
8. ¿Por qué debe normalizarse el error angular?
9. ¿Qué representa una matriz de covarianza?
10. ¿Qué representa una matriz de información?
11. ¿Cómo influye una restricción muy precisa en el coste?
12. ¿Qué diferencia existe entre una restricción de odometría y un cierre de ciclo?
13. ¿Qué es un prior?
14. ¿Qué significa libertad gauge?
15. ¿Por qué el error de una trayectoria puede redistribuirse?
16. ¿Cómo se obtiene el coste global?
17. ¿Qué es un factor?
18. ¿Por qué la matriz global suele ser dispersa?
19. ¿Para qué sirve una estimación inicial?
20. ¿Qué riesgo introduce un cierre de ciclo incorrecto?

---

### 5.1.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `01_grafo_restricciones_basico.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/01_grafo_restricciones_basico.py)

El ejemplo transforma una arista convencional en una **restricción matemática entre dos poses**. Los vértices contienen las estimaciones de las poses y la arista contiene:

- la medición relativa;
- las desviaciones estándar;
- la matriz de covarianza;
- la matriz de información;
- el sensor que produjo la medida;
- el sistema de referencia en el que está expresada.

El grafo utilizado es:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

Los valores deterministas del ejemplo son:

```python
MEDICION_Z01 = np.array([3.0, 0.5, radians(10.0)], dtype=float)
SIGMAS_Z01 = np.array([0.20, 0.30, radians(5.0)], dtype=float)


```

Por tanto:

```text
x0            = (1.0 m, 1.0 m, 0°)
x1 inicial    = (4.2 m, 2.0 m, 18°)
z01           = (3.0 m, 0.5 m, 10°)
sigmas z01    = (0.20 m, 0.30 m, 5°)
x1 esperada   = (4.0 m, 1.5 m, 10°)
```

#### Normalización angular

Los ángulos se normalizan al intervalo:

$$
[-\pi,\pi)
$$

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    return (float(angulo) + pi) % (2.0 * pi) - pi
```

Esto evita interpretar como grande una diferencia angular que atraviesa el límite entre $-\pi$ y $\pi$.

Por ejemplo, $358^\circ$ se normaliza como $-2^\circ$.

#### Conversión entre poses y matrices homogéneas

Una pose plana se representa como:

$$
x=
\begin{bmatrix}
x & y & \theta
\end{bmatrix}^T
$$

La función siguiente la convierte en una matriz homogénea de $SE(2)$:

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    x, y, theta = np.asarray(pose, dtype=float)
    c = cos(theta)
    s = sin(theta)

    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

La operación inversa recupera la pose desde la matriz:

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea SE(2) en una pose (x, y, theta)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener dimensiones 3x3.")

    theta = atan2(matriz[1, 0], matriz[0, 0])

    return np.array(
        [
            matriz[0, 2],
            matriz[1, 2],
            normalizar_angulo(theta),
        ],
        dtype=float,
    )
```

Estas dos funciones permiten realizar las composiciones e inversiones mediante multiplicación matricial.

#### Composición de poses

La composición:

$$
x_j=x_i\oplus z_{ij}
$$

se implementa con:

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante composición de transformaciones."""

    matriz_compuesta = pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    return matriz_a_pose_se2(matriz_compuesta)
```

En este ejemplo se utiliza para calcular dónde debería encontrarse `x1` después de aplicar la medición `z01` sobre `x0`.

#### Inversa de una pose

La transformación inversa permite cambiar el sentido o el sistema de referencia de una pose:

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose SE(2)."""

    matriz_inversa = np.linalg.inv(pose_a_matriz_se2(pose))
    return matriz_a_pose_se2(matriz_inversa)
```

#### Relación relativa predicha

La relación que predicen los valores actuales de las poses es:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

```python
def calcular_pose_relativa(pose_i, pose_j):
    """Calcula la pose de j expresada en el sistema local de i."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

Para el estado inicial del ejemplo se obtiene aproximadamente:

```text
ẑ01 = (3.2 m, 1.0 m, 18°)
```

Esta predicción no coincide con la medición de odometría.

#### Pose esperada a partir de la medición

```python
def calcular_pose_esperada(pose_i, medicion_relativa):
    """Propaga una medición relativa desde la pose de origen."""

    return componer_poses_se2(pose_i, medicion_relativa)
```

La operación realizada es:

$$
x_1^*=x_0\oplus z_{01}
$$

y produce:

```text
x1* = (4.0 m, 1.5 m, 10°)
```

#### Residuo en SE(2)

El residuo compara la medición con la relación predicha:

$$
e_{01}=z_{01}^{-1}\oplus\hat z_{01}
$$

```python
def calcular_residuo_se2(medicion, prediccion):
    """Calcula z^-1 ⊕ z_hat y devuelve un vector (ex, ey, e_theta)."""

    residuo = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

El residuo inicial calculado es aproximadamente:

```text
ex     = 0.283786 m
ey     = 0.457674 m
etheta = 0.139626 rad = 8°
```

Los componentes traslacionales no coinciden exactamente con la diferencia global entre las posiciones porque el residuo se expresa en el sistema de referencia de la medición.

#### Error visual global

Para acompañar la explicación geométrica se calcula también una diferencia intuitiva entre la pose esperada y la pose actual:

```python
def calcular_error_visual_global(pose_esperada, pose_actual):
    """Error intuitivo dibujado entre la pose esperada y la actual."""

    return np.array(
        [
            pose_actual[0] - pose_esperada[0],
            pose_actual[1] - pose_esperada[1],
            normalizar_angulo(pose_actual[2] - pose_esperada[2]),
        ],
        dtype=float,
    )
```

En coordenadas globales:

```text
Δx = 0.20 m
Δy = 0.50 m
Δθ = 8°
```

Este vector es útil para dibujar la flecha roja de error, aunque el coste matemático se calcula con el residuo de $SE(2)$.

#### Matriz de covarianza

Las desviaciones estándar de la medición se convierten en una covarianza diagonal:

$$
\Sigma_{01}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

```python
def crear_covarianza(sigmas):
    """Crea una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return np.diag(sigmas**2)
```

La función comprueba que:

- existan exactamente tres desviaciones estándar;
- todas sean positivas.

#### Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{01}=\Sigma_{01}^{-1}
$$

```python
def calcular_matriz_informacion(covarianza):
    """Calcula Ω = Σ^-1 comprobando que la matriz sea invertible."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener dimensiones 3x3.")

    if not np.allclose(covarianza, covarianza.T):
        raise ValueError("La covarianza debe ser simétrica.")

    autovalores = np.linalg.eigvalsh(covarianza)

    if np.any(autovalores <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

Antes de invertirla se comprueba que la covarianza:

- tenga dimensiones $3\times3$;
- sea simétrica;
- sea definida positiva.

Una varianza pequeña produce un valor de información grande y, por tanto, una penalización mayor para el error correspondiente.

#### Error cuadrático sin ponderar

```python
def calcular_error_cuadratico(residuo):
    """Calcula ||e||² sin ponderación."""

    residuo = np.asarray(residuo, dtype=float)
    return float(residuo.T @ residuo)
```

La expresión utilizada es:

$$
\lVert e_{01}\rVert^2=e_{01}^Te_{01}
$$

Este valor no considera que las distintas componentes tengan precisiones diferentes.

#### Coste ponderado de la restricción

```python
def calcular_error_ponderado(residuo, informacion):
    """Calcula el coste de Mahalanobis eᵀΩe."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    return float(residuo.T @ informacion @ residuo)
```

El coste de Mahalanobis es:

$$
E_{01}=e_{01}^T\Omega_{01}e_{01}
$$

En el estado inicial:

```text
E01 = 6.900754
```

Después de corregir `x1` para hacerla coincidir con la pose esperada:

```text
E01 ≈ 0
```

#### Interpolación de la corrección

La corrección visual mueve progresivamente `x1` desde su estimación inicial hasta la pose que satisface la restricción:

```python
def interpolar_pose(pose_inicial, pose_final, alpha):
    """Interpola traslación y el camino angular más corto entre dos poses."""

    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer al intervalo [0, 1].")

    pose_inicial = np.asarray(pose_inicial, dtype=float)
    pose_final = np.asarray(pose_final, dtype=float)

    diferencia_angular = normalizar_angulo(
        pose_final[2] - pose_inicial[2]
    )

    return np.array(
        [
            (1.0 - alpha) * pose_inicial[0] + alpha * pose_final[0],
            (1.0 - alpha) * pose_inicial[1] + alpha * pose_final[1],
            normalizar_angulo(
                pose_inicial[2] + alpha * diferencia_angular
            ),
        ],
        dtype=float,
    )
```

La traslación se interpola linealmente. La orientación sigue el camino angular normalizado más corto.

La parte del script que genera los pasos de corrección es:

```python
for index in range(1, correction_steps + 1):
    alpha = index / correction_steps
    current_pose = interpolar_pose(
        POSE_X1_INICIAL,
        expected_pose,
        alpha,
    )
    evaluation = evaluar_restriccion(graph, current_pose)

    add(
        evaluation,
        "correction",
        (
            f"Corrección de x1: paso {index}/{correction_steps}. "
            "La predicción se acerca a la medición y el coste disminuye."
        ),
        correction_alpha=alpha,
        focus="correction",
        show_constraint_details=True,
        show_geometry=True,
        show_pose_x0=True,
        show_pose_x1=True,
        show_expected_pose=True,
        show_measurement=True,
        show_prediction=True,
        show_translation_error=True,
        show_angular_error=True,
        show_uncertainty=True,
        show_prior=True,
        show_cost=True,
    )
```

En cada paso se vuelven a calcular:

```text
predicción
residuo
error visual
error cuadrático
coste ponderado
```

Por ello, los valores mostrados durante la animación no están precalculados manualmente: proceden de evaluar nuevamente la restricción.

#### Creación del grafo de restricciones

```python
def crear_grafo_restricciones():
    """Crea dos poses, un prior y una restricción relativa de odometría."""

    covarianza = crear_covarianza(SIGMAS_Z01)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.DiGraph()
    graph.graph["name"] = "Restricción básica entre dos poses"
    graph.graph["prior"] = {
        "node": "x0",
        "mean": POSE_X0.copy(),
        "fixed": True,
        "description": "La primera pose fija el sistema de referencia.",
    }

    graph.add_node(
        "x0",
        pose=POSE_X0.copy(),
        fixed=True,
        label="x0",
        description="Pose inicial fijada por un prior.",
    )
    graph.add_node(
        "x1",
        pose=POSE_X1_INICIAL.copy(),
        fixed=False,
        label="x1",
        description="Pose actual con error respecto a la medición.",
    )

    graph.add_edge(
        "x0",
        "x1",
        relation="restriccion_relativa",
        sensor="odometria",
        measurement=MEDICION_Z01.copy(),
        sigmas=SIGMAS_Z01.copy(),
        covariance=covarianza,
        information=informacion,
        frame="x0",
    )

    return graph
```

El grafo contiene exactamente dos vértices:

```text
x0: pose fijada por el prior
x1: pose variable que debe corregirse
```

La arista dirigida `x0 → x1` almacena:

```text
relation    = restriccion_relativa
sensor      = odometria
measurement = z01
sigmas      = desviaciones estándar
covariance  = Σ01
information = Ω01
frame       = x0
```

La dirección indica que la medición describe la pose de `x1` respecto al sistema local de `x0`.

#### Evaluación completa de la restricción

```python
def evaluar_restriccion(graph, pose_x1):
    """Calcula predicción, residuo, error visual y costes de la arista."""

    pose_x0 = np.asarray(graph.nodes["x0"]["pose"], dtype=float)
    edge = graph.edges["x0", "x1"]
    medicion = np.asarray(edge["measurement"], dtype=float)
    informacion = np.asarray(edge["information"], dtype=float)

    prediccion = calcular_pose_relativa(pose_x0, pose_x1)
    pose_esperada = calcular_pose_esperada(pose_x0, medicion)
    residuo = calcular_residuo_se2(medicion, prediccion)
    error_visual = calcular_error_visual_global(pose_esperada, pose_x1)

    return {
        "pose_x0": pose_x0.copy(),
        "pose_x1": np.asarray(pose_x1, dtype=float).copy(),
        "pose_x1_esperada": pose_esperada,
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "residual": residuo,
        "visual_error": error_visual,
        "unweighted_error": calcular_error_cuadratico(residuo),
        "weighted_error": calcular_error_ponderado(residuo, informacion),
        "covariance": np.asarray(edge["covariance"], dtype=float).copy(),
        "information": informacion.copy(),
        "sigmas": np.asarray(edge["sigmas"], dtype=float).copy(),
    }
```

Esta función reúne todos los cálculos necesarios:

1. recupera `x0` y los atributos de la arista;
2. calcula la relación relativa predicha;
3. calcula la pose esperada;
4. obtiene el residuo en $SE(2)$;
5. obtiene el error visual global;
6. calcula el error sin ponderar;
7. calcula el coste ponderado;
8. devuelve la covarianza, la información y las desviaciones estándar.

De esta forma, una sola llamada produce toda la información utilizada para comparar el estado actual con la medición.

#### Validación de las operaciones en SE(2)

```python
def validar_transformaciones():
    """Comprueba identidad, inversión, composición y normalización angular."""

    identity_pose = np.zeros(3, dtype=float)
    test_pose = np.array([2.0, -1.0, radians(37.0)], dtype=float)

    if not np.allclose(
        componer_poses_se2(test_pose, identity_pose),
        test_pose,
        atol=1e-10,
    ):
        raise ValueError("La identidad por la derecha no se cumple.")

    if not np.allclose(
        componer_poses_se2(identity_pose, test_pose),
        test_pose,
        atol=1e-10,
    ):
        raise ValueError("La identidad por la izquierda no se cumple.")

    composed_inverse = componer_poses_se2(test_pose, invertir_pose_se2(test_pose))

    if not np.allclose(composed_inverse, identity_pose, atol=1e-10):
        raise ValueError("La inversión SE(2) no produce la identidad.")

    wrapped = normalizar_angulo(radians(358.0))

    if not np.isclose(degrees(wrapped), -2.0, atol=1e-10):
        raise ValueError("La normalización angular no trata correctamente 358°.")
```

Se comprueba que:

- la pose identidad no modifica otra pose;
- la identidad funciona por la izquierda y por la derecha;
- una pose compuesta con su inversa produce la identidad;
- $358^\circ$ se normaliza correctamente como $-2^\circ$.

#### Validación del grafo

```python
def validar_grafo_restricciones(graph):
    """Comprueba nodos, prior, medición e incertidumbre del ejemplo."""

    if not isinstance(graph, nx.DiGraph):
        raise TypeError("El grafo debe ser un nx.DiGraph.")

    if set(graph.nodes()) != {"x0", "x1"}:
        raise ValueError("El ejemplo debe contener exactamente x0 y x1.")

    if not graph.has_edge("x0", "x1"):
        raise ValueError("Debe existir la restricción dirigida x0→x1.")

    if not graph.nodes["x0"].get("fixed", False):
        raise ValueError("x0 debe estar fijada por un prior.")

    edge = graph.edges["x0", "x1"]

    for field in (
        "measurement",
        "covariance",
        "information",
        "sensor",
    ):
        if field not in edge:
            raise ValueError(f"Falta el atributo de arista {field!r}.")

    covariance = np.asarray(edge["covariance"], dtype=float)
    information = np.asarray(edge["information"], dtype=float)

    if not np.allclose(covariance @ information, np.eye(3), atol=1e-10):
        raise ValueError("ΣΩ debe ser la matriz identidad.")
```

La validación exige:

- un `nx.DiGraph`;
- exactamente los nodos `x0` y `x1`;
- la arista dirigida `x0 → x1`;
- un prior que fije `x0`;
- medición, covarianza, información y sensor en la arista;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba los valores esenciales antes y después de la corrección."""

    initial = result["initial"]
    final = result["final"]
    expected_pose = result["expected_pose"]

    if initial["weighted_error"] <= 0.0:
        raise ValueError("El coste inicial debe ser positivo.")

    if not np.allclose(
        expected_pose,
        np.array([4.0, 1.5, radians(10.0)]),
        atol=1e-10,
    ):
        raise ValueError("La pose esperada no coincide con x0 ⊕ z01.")

    if not np.allclose(final["residual"], np.zeros(3), atol=1e-10):
        raise ValueError("El residuo final debe ser aproximadamente cero.")

    if final["weighted_error"] > 1e-16:
        raise ValueError("El coste final debe ser aproximadamente cero.")

    if initial["weighted_error"] <= final["weighted_error"]:
        raise ValueError("La corrección debe reducir el coste.")

    if len(result["states"]) < 45:
        raise ValueError("La animación debe contener suficientes estados didácticos.")

    graph.nodes["x1"]["pose"] = expected_pose.copy()
    graph.edges["x0", "x1"]["initial_prediction"] = initial["prediction"].copy()
    graph.edges["x0", "x1"]["initial_residual"] = initial["residual"].copy()
    graph.edges["x0", "x1"]["initial_weighted_error"] = initial[
        "weighted_error"
    ]
    graph.edges["x0", "x1"]["final_prediction"] = final["prediction"].copy()
    graph.edges["x0", "x1"]["final_residual"] = final["residual"].copy()
    graph.edges["x0", "x1"]["final_weighted_error"] = final[
        "weighted_error"
    ]
```

La comprobación final verifica que:

- el coste inicial sea positivo;
- la pose esperada sea `(4.0, 1.5, 10°)`;
- el residuo final sea aproximadamente cero;
- el coste final sea aproximadamente cero;
- la corrección reduzca el coste;
- exista una secuencia suficientemente extensa de estados didácticos.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Vértices | 2 |
| Restricciones relativas | 1 |
| Prior | 1 |
| Estados de animación | 53 |
| Coste ponderado inicial | `6.900754` |
| Coste ponderado final | `≈ 0` |
| Error global inicial en $x$ | `0.20 m` |
| Error global inicial en $y$ | `0.50 m` |
| Error angular inicial | `8°` |
| Pose corregida | `(4.0 m, 1.5 m, 10°)` |

---

### 5.1.46. Resultado visual

![Grafo básico de restricciones entre dos poses](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/01_grafo_restricciones_basico.png)

La imagen resume la transición desde una conexión convencional hasta una restricción matemática entre poses.

En la vista geométrica se distinguen:

- `x0`, fijada por un prior;
- la posición inicial de `x1`;
- la posición esperada según la medición;
- la posición corregida;
- la transformación relativa medida;
- la transformación predicha;
- la incertidumbre de la medición;
- el error de traslación y orientación.

El panel del grafo muestra que la arista `x0 → x1` no representa únicamente conectividad. Contiene la medición $z_{01}$, la covarianza $\Sigma_{01}$, la información $\Omega_{01}$, el residuo y el coste.

La comparación numérica permite observar el objetivo de la corrección:

```text
Antes:
medición ≠ predicción
residuo distinto de cero
coste = 6.900754

Después:
medición ≈ predicción
residuo ≈ 0
coste ≈ 0
```

El pequeño pose graph incluido al final anticipa el siguiente paso: cuando existen muchas poses, odometrías y cierres de ciclo, la optimización debe reducir simultáneamente la suma de los costes de todas las aristas.

---

### 5.1.47. Vídeo o demostración visual

[01_grafo_restricciones_basico.webm](https://github.com/user-attachments/assets/2c1dc9c2-2a4f-4f02-84d3-492306ef0632)

El vídeo recoge la animación completa de principio a fin.

La demostración comienza con dos vértices unidos por una arista convencional. A continuación, la arista incorpora una medición de odometría, una covarianza y una matriz de información, convirtiéndose en una restricción matemática.

Durante la animación se muestran progresivamente:

1. la conexión inicial entre `x0` y `x1`;
2. la medición relativa `z01`;
3. las poses y sus sistemas de referencia locales;
4. la pose esperada `x1*`;
5. la relación predicha por las estimaciones actuales;
6. el error de traslación;
7. el error angular;
8. el residuo completo en $SE(2)$;
9. la incertidumbre de la medición;
10. la matriz de información;
11. el coste ponderado de la arista;
12. el prior que fija `x0`;
13. la corrección progresiva de `x1`;
14. la reducción del residuo y del coste;
15. la transición final hacia un pose graph con varias restricciones.

La parte central del vídeo muestra cómo `x1` se desplaza desde:

```text
(4.2 m, 2.0 m, 18°)
```

hasta:

```text
(4.0 m, 1.5 m, 10°)
```

A medida que la pose se corrige, la predicción se aproxima a la medición y el coste ponderado disminuye hasta un valor aproximadamente nulo.

La animación no implementa todavía un algoritmo completo como Gauss-Newton o Levenberg–Marquardt. La interpolación sirve para visualizar el objetivo que tendrá posteriormente el optimizador:

$$
\underset{x}{\operatorname{minimizar}}
\sum_{(i,j)\in E}
e_{ij}^T\Omega_{ij}e_{ij}
$$

El vídeo funciona, por tanto, como transición entre un grafo convencional y la formulación matemática utilizada en Pose Graph SLAM.

---

### 5.1.48. Resumen rápido

- En un grafo de restricciones, los vértices representan variables.
- Las aristas representan mediciones o factores matemáticos.
- Una medición relativa indica cómo debería relacionarse una variable con otra.
- El estado actual permite calcular una medición predicha.
- La diferencia entre predicción y medición produce un residuo.
- En poses 2D deben utilizarse composición e inversión de transformaciones.
- Los ángulos deben normalizarse.
- La covarianza representa incertidumbre.
- La matriz de información representa la fuerza de una restricción.
- El coste ponderado puede escribirse como \(e^T\Omega e\).
- La odometría crea restricciones entre poses consecutivas.
- Un cierre de ciclo conecta poses alejadas y corrige deriva.
- Un prior fija una referencia.
- Sin prior existe libertad gauge.
- El coste global es la suma de los costes locales.
- La optimización busca un compromiso entre medidas ruidosas.
- Cada restricción afecta únicamente a unas pocas variables.
- Esa estructura produce matrices dispersas.
- Los jacobianos indican cómo cambia el error al modificar las variables.
- Una restricción incorrecta puede deformar todo el resultado.

---

### 5.1.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Introduce vértices y aristas antes de añadirles variables, mediciones y funciones de error |
| [1.5. Grafos ponderados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#15-grafos-ponderados) | Ayuda a entender que una arista puede almacenar información adicional, aunque una matriz de información es más rica que un peso escalar |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar atributos en vértices y aristas |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Allí una arista representa un movimiento posible; aquí representa una medición que restringe poses |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Permite comparar grafos de configuraciones con grafos de variables estimadas |
| [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos) | Muestra que las aristas pueden tener significado; en este apartado ese significado se convierte además en una función matemática |
| [5.2. Optimización en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-optimización-en-grafos) | Desarrolla cómo minimizar la suma de errores definida por las restricciones |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#61-introducción-a-slam) | Presenta el problema de estimar simultáneamente la trayectoria y el mapa |
| [6.2. Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Aplica directamente los vértices de pose, las restricciones, los residuos y la optimización |
| [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#71-librerías-y-herramientas-de-optimización-de-grafos) | Relaciona estas ecuaciones con implementaciones en bibliotecas especializadas |

---

### 5.1.50. Siguiente lectura recomendada

Después de comprender que las aristas pueden representar restricciones matemáticas, la lectura principal es:

1. [5.2. Optimización en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-optimización-en-grafos)  
   Para estudiar cómo se combinan todos los residuos y cómo se actualizan las variables para reducir el coste global.

También resultan útiles:

2. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#61-introducción-a-slam)  
   Para situar las restricciones dentro del problema completo de localización y mapeado.

3. [6.2. Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para aplicar la formulación a trayectorias, odometría, observaciones y cierres de ciclo.

4. [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#71-librerías-y-herramientas-de-optimización-de-grafos)  
   Para conocer cómo se representan estas variables y factores en software.

> **Idea de continuidad:**  
> Este apartado ha definido qué error aporta cada arista. El siguiente paso es reunir todos esos errores en una única función y calcular cómo deben modificarse los vértices para reducirla.

---

<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

En un problema de estimación intervienen varios elementos que pueden parecer similares, pero que cumplen funciones diferentes:

```text
variable estimada
medición del sensor
predicción del modelo
error o residuo
```

Confundirlos dificulta comprender la optimización en grafos.

La idea fundamental es:

```text
El sensor proporciona una medición.

Las variables actuales permiten predecir
qué debería haber medido el sensor.

La diferencia entre medición y predicción
produce un residuo.

El optimizador modifica las variables
para reducir los residuos.
```

En un grafo de poses:

```text
x₀ ── z₀₁ ──> x₁
```

los símbolos no representan lo mismo:

- \(x_0\) y \(x_1\) son variables estimadas;
- \(z_{01}\) es una medición relativa;
- \(h(x_0,x_1)\) es la predicción del modelo;
- \(e_{01}\) es el residuo de la restricción.

```mermaid
flowchart LR
    A["Variables estimadas x"]
    B["Modelo de medición h(x)"]
    C["Predicción ẑ"]
    D["Sensor"]
    E["Medición z"]
    F["Residuo e"]
    G["Coste"]
    H["Optimización"]

    A --> B
    B --> C
    D --> E
    C --> F
    E --> F
    F --> G
    G --> H
    H --> A

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matemáticas-para-optimización-en-grafos"
```

---

### 5.2.1. Idea central

En estimación, una medición no es la variable que se desea conocer.

Por ejemplo:

```text
Variable:
pose real del robot

Medición:
desplazamiento indicado por la odometría

Predicción:
desplazamiento que implican las poses estimadas

Residuo:
diferencia entre la medición y la predicción
```

La optimización no cambia la medición registrada por el sensor.

Modifica las variables estimadas para que las predicciones sean más compatibles con las mediciones.

---

### 5.2.2. Los cuatro elementos del problema

La estructura mínima de una restricción puede escribirse como:

$$
z = h(x) + \varepsilon
$$

donde:

- \(x\) representa las variables desconocidas;
- \(h(x)\) es el modelo que predice la medición;
- \(z\) es la medición observada;
- \(\varepsilon\) representa ruido y errores no modelados.

A partir de una estimación actual \(\hat x\), se calcula:

$$
\hat z = h(\hat x)
$$

y el residuo:

$$
e = \hat z - z
$$

En variables geométricas, la resta puede sustituirse por una operación específica del espacio de poses.

---

### 5.2.3. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir estado real y estado estimado;
2. identificar las variables de un problema;
3. distinguir una medición absoluta de una relativa;
4. interpretar el ruido de un sensor;
5. definir una función de predicción;
6. calcular una medición predicha;
7. distinguir predicción y pose esperada;
8. calcular un residuo escalar;
9. interpretar un residuo vectorial;
10. separar error de traslación y error angular;
11. normalizar diferencias angulares;
12. diferenciar error verdadero y residuo;
13. interpretar covarianza e información;
14. calcular un error cuadrático;
15. comprender el coste de Mahalanobis;
16. entender cómo intervienen varias mediciones;
17. reconocer la conexión con mínimos cuadrados;
18. identificar errores comunes de modelado;
19. comprender la base matemática de Pose Graph SLAM.

---

### 5.2.4. Variable desconocida

Una variable representa una cantidad que se desea estimar.

Puede ser:

- una posición;
- una orientación;
- una pose completa;
- un landmark;
- una velocidad;
- un sesgo de sensor;
- un parámetro de calibración;
- una transformación entre sensores.

En un pose graph 2D, una variable típica es:

$$
x_i =
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

La variable existe matemáticamente aunque su valor verdadero no sea conocido.

---

### 5.2.5. Estado verdadero y estimación

Conviene distinguir:

```text
x verdadero:
valor físico real, normalmente desconocido

x estimado:
valor que mantiene actualmente el algoritmo
```

Se pueden representar como:

$$
x_i^{\text{verdadero}}
$$

y:

$$
\hat x_i
$$

El algoritmo trabaja con \(\hat x_i\), porque el valor verdadero no está disponible directamente.

En muchos textos se escribe simplemente \(x_i\) para referirse a la variable o a su estimación actual. El contexto determina el significado.

---

### 5.2.6. Error verdadero de una estimación

Si se conociera el estado real, el error de estimación podría escribirse como:

$$
\tilde x_i = \hat x_i - x_i^{\text{verdadero}}
$$

Sin embargo, en SLAM el estado verdadero suele ser desconocido.

Por ello, durante la optimización no puede calcularse directamente ese error.

Lo que sí puede calcularse es la incompatibilidad entre:

- una medición;
- la medición predicha por las variables actuales.

Esa incompatibilidad se denomina **residuo**.

---

### 5.2.7. Estimación inicial

Los algoritmos iterativos comienzan con una estimación inicial:

$$
x^{(0)}
$$

Después generan sucesivas estimaciones:

$$
x^{(1)}, x^{(2)}, x^{(3)}, \ldots
$$

En un problema de poses, la estimación inicial puede proceder de:

- integración de odometría;
- GPS;
- detección visual;
- una configuración conocida;
- la solución del instante anterior;
- una inicialización manual.

La predicción y el residuo cambian cada vez que cambian las variables.

---

### 5.2.8. Medición del sensor

Una medición es un dato observado.

Se suele representar mediante:

$$
z
$$

o, para una relación entre variables:

$$
z_{ij}
$$

Una medición puede proceder de:

- encoders;
- odometría visual;
- lidar;
- IMU;
- GPS;
- cámara;
- sensor de profundidad;
- alineamiento de nubes de puntos;
- reconocimiento de lugares.

Una vez registrada, la medición se considera un dato del problema. El optimizador no la desplaza para que coincida con las variables.

---

### 5.2.9. Medición absoluta

Una medición absoluta relaciona una variable con un sistema de referencia externo.

Ejemplos:

```text
GPS:
posición del robot en coordenadas globales

baliza conocida:
pose del robot respecto a una referencia fija

prior:
valor esperado de una variable
```

Una medición absoluta puede escribirse como:

$$
z_i \approx x_i
$$

Su residuo depende de una sola variable.

---

### 5.2.10. Medición relativa

Una medición relativa relaciona dos variables.

En Pose Graph SLAM:

$$
z_{ij}
$$

describe la transformación desde la pose \(x_i\) hasta la pose \(x_j\).

Por ejemplo:

```text
z₀₁ =
avanzar 3.0 m
desplazarse 0.5 m lateralmente
girar 10°
```

La medición se expresa normalmente en el sistema local de la pose de origen.

---

### 5.2.11. Medición y valor verdadero

Una medición no suele coincidir exactamente con el valor verdadero.

Un modelo sencillo es:

$$
z = z^{\text{verdadero}} + \varepsilon
$$

donde \(\varepsilon\) representa ruido.

Por tanto:

```text
medición ≠ verdad exacta
```

La medición es una observación imperfecta del mundo.

---

### 5.2.12. Ruido de medición

El ruido puede deberse a:

- resolución limitada;
- vibración;
- deslizamiento;
- iluminación;
- cuantización;
- calibración imperfecta;
- temperatura;
- latencia;
- asociación de datos;
- aproximaciones numéricas.

Frecuentemente se utiliza un modelo gaussiano:

$$
\varepsilon \sim \mathcal{N}(0,\Sigma)
$$

Esto significa que el ruido tiene media cero y covarianza \(\Sigma\).

No implica que todos los sensores reales sean perfectamente gaussianos. Es una aproximación matemática útil.

---

### 5.2.13. Incertidumbre de la medición

Dos sensores pueden proporcionar medidas diferentes y tener distinta confianza.

Ejemplo:

```text
Sensor A:
z = 3.00 m
σ = 0.05 m

Sensor B:
z = 3.20 m
σ = 0.80 m
```

La primera medición es mucho más precisa.

La incertidumbre no indica cuánto error contiene exactamente una medida concreta. Indica la dispersión esperada del sensor o del proceso de medición.

---

### 5.2.14. Predicción del modelo

La predicción es el valor que debería observar el sensor si las variables actuales fueran correctas.

Se escribe:

$$
\hat z = h(\hat x)
$$

donde \(h\) es el modelo de medición.

La predicción:

- no procede directamente del sensor;
- se calcula a partir de las variables;
- cambia cuando cambian las variables;
- debe expresarse en el mismo espacio que la medición.

---

### 5.2.15. Función de medición

La función:

$$
h(x)
$$

convierte el estado en una magnitud comparable con el sensor.

Ejemplos:

#### Sensor de posición

$$
h(x_i)=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

#### Distancia a un landmark

$$
h(x_i,l_j)=
\sqrt{(l_{x_j}-p_{x_i})^2+(l_{y_j}-p_{y_i})^2}
$$

#### Pose relativa

$$
h(x_i,x_j)=x_i^{-1}\oplus x_j
$$

Cada tipo de sensor necesita un modelo adecuado.

---

### 5.2.16. Predicción no es simulación arbitraria

La palabra predicción puede confundirse con adivinar un valor futuro.

En este contexto significa:

> Calcular qué medida debería producir el sensor para los valores actuales de las variables.

Puede tratarse de una relación entre estados del pasado.

Por ejemplo, en un pose graph se predice la odometría entre dos poses ya registradas.

---

### 5.2.17. Ejemplo unidimensional

Supongamos dos posiciones estimadas:

$$
\hat x_0=1.0\text{ m}
$$

$$
\hat x_1=4.7\text{ m}
$$

La medición relativa es:

$$
z_{01}=3.5\text{ m}
$$

El modelo es:

$$
h(x_0,x_1)=x_1-x_0
$$

La predicción es:

$$
\hat z_{01}=4.7-1.0=3.7\text{ m}
$$

El residuo es:

$$
e_{01}=3.7-3.5=0.2\text{ m}
$$

---

### 5.2.18. Ejemplo 2D con dos poses

Consideremos:

```text
x₀ estimada:
(1.0 m, 1.0 m, 0°)

x₁ estimada:
(4.2 m, 2.0 m, 18°)

medición z₀₁:
(3.0 m, 0.5 m, 10°)
```

La medición indica dónde debería encontrarse \(x_1\) respecto a \(x_0\).

Las poses actuales producen una relación diferente.

El futuro código del apartado mostrará simultáneamente:

- la medición;
- la predicción;
- el residuo entre ambas.

---

### 5.2.19. Sistemas de referencia

Antes de comparar dos magnitudes deben expresarse en sistemas de referencia compatibles.

La medición relativa:

$$
z_{ij}
$$

suele expresarse en el sistema local de \(x_i\).

La posición global de \(x_j\) no puede compararse directamente con \(z_{ij}\).

Primero debe calcularse la relación relativa predicha:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Entonces medición y predicción pertenecen al mismo espacio.

---

### 5.2.20. Composición de poses

La composición:

$$
x_j=x_i\oplus z_{ij}
$$

permite aplicar una transformación relativa a una pose.

En dos dimensiones:

$$
x_i=
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix}
,\qquad
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
$$

y:

$$
x_i\oplus z_{ij}=
\begin{bmatrix}
x_i+\cos\theta_i\Delta x-\sin\theta_i\Delta y\\
y_i+\sin\theta_i\Delta x+\cos\theta_i\Delta y\\
\theta_i+\Delta\theta
\end{bmatrix}
$$

La orientación final debe normalizarse.

---

### 5.2.21. Inversa de una pose

La inversa permite expresar una pose desde el sistema local de otra.

La predicción relativa se calcula con:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Interpretación:

```text
Según las estimaciones actuales,
¿dónde aparece xⱼ vista desde xᵢ?
```

Esta predicción puede compararse con la medición relativa del sensor.

---

### 5.2.22. Medición y pose esperada

La medición relativa puede utilizarse para obtener una pose esperada:

$$
x_j^*=x_i\oplus z_{ij}
$$

Deben distinguirse:

```text
zᵢⱼ:
medición relativa

xⱼ*:
pose global esperada al aplicar la medición

xⱼ:
estimación global actual
```

La comparación principal de una restricción se realiza normalmente entre \(z_{ij}\) y \(\hat z_{ij}\).

La comparación entre \(x_j^*\) y \(x_j\) es muy útil para la representación visual.

---

### 5.2.23. Tabla de conceptos

| Concepto | Símbolo | Procedencia | Cambia al optimizar |
|---|---|---|---|
| Variable estimada | \(\hat x\) | Estado mantenido por el algoritmo | Sí |
| Medición | \(z\) | Sensor o fuente externa | No |
| Predicción | \(\hat z=h(\hat x)\) | Modelo aplicado a las variables | Sí |
| Residuo | \(e\) | Comparación entre predicción y medición | Sí |
| Covarianza | \(\Sigma\) | Modelo de incertidumbre | Normalmente no |
| Información | \(\Omega=\Sigma^{-1}\) | Peso de la medición | Normalmente no |

Esta tabla resume el flujo del problema.

---

### 5.2.24. Definición de residuo

En un caso euclídeo sencillo:

$$
e=z_{\text{predicha}}-z_{\text{medida}}
$$

o:

$$
e=h(x)-z
$$

Algunos textos utilizan el signo contrario:

$$
e=z-h(x)
$$

Ambas convenciones pueden ser válidas si se utilizan de forma coherente.

En un coste cuadrático, cambiar el signo de todo el residuo no cambia el valor:

$$
(-e)^T\Omega(-e)=e^T\Omega e
$$

---

### 5.2.25. El signo del residuo

Aunque el coste cuadrático no cambia con el signo global, la convención afecta a:

- los jacobianos;
- las ecuaciones de actualización;
- la interpretación de las flechas;
- la depuración del código.

Por ello debe documentarse claramente si se utiliza:

```text
predicción - medición
```

o:

```text
medición - predicción
```

No deben mezclarse ambas convenciones dentro del mismo algoritmo.

---

### 5.2.26. Residuo en SE(2)

En poses 2D no siempre es adecuado restar directamente los vectores.

Una formulación habitual es:

$$
e_{ij}=z_{ij}^{-1}\oplus
\left(x_i^{-1}\oplus x_j\right)
$$

Primero se calcula la predicción:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Después se expresa la discrepancia entre medición y predicción como otra transformación.

Finalmente se convierte a un vector:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

---

### 5.2.27. Error de traslación

Las primeras componentes del residuo representan discrepancias traslacionales:

$$
e_t=
\begin{bmatrix}
e_x\\
e_y
\end{bmatrix}
$$

Su norma es:

$$
\lVert e_t\rVert=
\sqrt{e_x^2+e_y^2}
$$

En una figura puede representarse mediante una flecha entre:

- el extremo de la medición;
- el extremo de la predicción.

La dirección de la flecha depende de la convención de residuo elegida.

---

### 5.2.28. Error angular

La componente angular representa la diferencia de orientación:

$$
e_\theta
$$

Puede visualizarse como un arco entre:

- la orientación predicha;
- la orientación medida.

No debe tratarse como una diferencia lineal sin considerar la periodicidad.

---

### 5.2.29. Normalización angular

Los ángulos equivalentes difieren en múltiplos de \(2\pi\).

Por ello se utiliza una función de normalización:

$$
\operatorname{wrap}(\theta)
\in[-\pi,\pi)
$$

Ejemplo:

```text
predicción = 179°
medición   = -179°
```

La resta directa produce:

```text
358°
```

pero el residuo angular correcto es aproximadamente:

```text
-2°
```

---

### 5.2.30. Residuo frente a error verdadero

En conversación informal se utiliza a menudo la palabra “error” para referirse al residuo.

Matemáticamente conviene distinguir:

```text
error verdadero:
diferencia entre estimación y estado real

residuo:
diferencia entre medición y predicción
```

El error verdadero suele ser desconocido.

El residuo sí puede calcularse durante la optimización.

Reducir residuos suele mejorar la estimación, pero un residuo pequeño no garantiza por sí solo que el estado sea verdadero si el modelo o las mediciones son incorrectos.

---

### 5.2.31. Error visual y residuo matemático

Para explicar una restricción puede dibujarse:

```text
pose esperada → pose actual
```

Ese vector global es intuitivo.

Sin embargo, el residuo matemático puede estar expresado en:

- el sistema local de la medición;
- el espacio tangente de \(SE(2)\);
- coordenadas normalizadas;
- unidades ponderadas.

Por ello:

```text
flecha visual de error
```

y:

```text
vector utilizado en el coste
```

pueden no tener exactamente las mismas componentes.

Deben etiquetarse correctamente.

---

### 5.2.32. Residuo escalar

Algunos sensores producen una única magnitud.

Ejemplo: distancia a un landmark.

$$
z_{ij}=d_{ij}
$$

La predicción puede ser:

$$
\hat z_{ij}=
\sqrt{(l_x-p_x)^2+(l_y-p_y)^2}
$$

El residuo es escalar:

$$
e_{ij}=\hat z_{ij}-z_{ij}
$$

---

### 5.2.33. Residuo vectorial

Otros sensores producen varias componentes.

Una medición de pose relativa 2D produce:

$$
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
$$

El residuo correspondiente es:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

Cada componente puede tener:

- una unidad distinta;
- una escala distinta;
- una incertidumbre distinta.

---

### 5.2.34. El problema de las unidades

No es correcto sumar sin más:

```text
metros² + metros² + radianes²
```

porque traslación y rotación representan magnitudes diferentes.

El error cuadrático sin ponderar:

$$
e^Te
$$

puede resultar útil como indicador simple, pero depende de:

- las unidades;
- la escala;
- la parametrización.

La matriz de información permite ponderar cada componente.

---

### 5.2.35. Covarianza

La covarianza de una medición vectorial puede representarse como:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & \sigma_{xy} & \sigma_{x\theta}\\
\sigma_{xy} & \sigma_y^2 & \sigma_{y\theta}\\
\sigma_{x\theta} & \sigma_{y\theta} & \sigma_\theta^2
\end{bmatrix}
$$

La diagonal contiene varianzas.

Los términos fuera de la diagonal contienen correlaciones.

Una aproximación sencilla utiliza una matriz diagonal cuando se supone independencia entre componentes.

---

### 5.2.36. Matriz de información

La matriz de información es:

$$
\Omega=\Sigma^{-1}
$$

Interpreta la confianza de forma inversa:

```text
incertidumbre pequeña
→ información grande
→ mayor penalización

incertidumbre grande
→ información pequeña
→ menor penalización
```

La información permite comparar residuos teniendo en cuenta la precisión esperada.

---

### 5.2.37. Error cuadrático

Para un residuo escalar:

$$
E=e^2
$$

Para un residuo vectorial:

$$
E=e^Te
$$

Elevar al cuadrado:

- evita que errores positivos y negativos se cancelen;
- penaliza más las discrepancias grandes;
- produce una función diferenciable en muchos casos.

Esta es la base de los mínimos cuadrados.

---

### 5.2.38. Error ponderado

El coste ponderado de una medición es:

$$
E=e^T\Omega e
$$

Este valor también se denomina distancia de Mahalanobis al cuadrado.

No solo mide el tamaño geométrico del residuo.

Mide su tamaño en relación con la incertidumbre del sensor.

---

### 5.2.39. Interpretación probabilística

Bajo un modelo gaussiano:

$$
z\sim\mathcal{N}(h(x),\Sigma)
$$

la probabilidad de una medición disminuye al aumentar:

$$
e^T\Sigma^{-1}e
$$

Maximizar la probabilidad de las mediciones conduce, salvo términos constantes, a minimizar:

$$
e^T\Omega e
$$

Esta relación conecta:

- estimación estadística;
- máxima verosimilitud;
- mínimos cuadrados ponderados;
- optimización en grafos.

---

### 5.2.40. Varias mediciones

Un problema real contiene muchas mediciones:

$$
z_1,z_2,\ldots,z_m
$$

Cada una produce una predicción:

$$
\hat z_k=h_k(x)
$$

y un residuo:

$$
e_k=h_k(x)-z_k
$$

El coste global se construye sumando sus contribuciones:

$$
F(x)=
\sum_{k=1}^{m}
e_k(x)^T\Omega_k e_k(x)
$$

Cada arista del grafo aporta uno de estos términos.

---

### 5.2.41. Mediciones incompatibles

Con ruido, dos mediciones pueden no admitir una solución que las satisfaga exactamente.

Ejemplo:

```text
medición A:
x₁ - x₀ = 3.0 m

medición B:
x₁ - x₀ = 3.2 m
```

No puede cumplirse simultáneamente:

```text
3.0 m y 3.2 m
```

La solución dependerá de:

- la incertidumbre de A;
- la incertidumbre de B;
- otras restricciones;
- la estructura global del problema.

La optimización busca un compromiso.

---

### 5.2.42. Error local y estado global

Una medición suele depender de pocas variables.

Por ejemplo:

$$
e_{ij}=e(x_i,x_j)
$$

El residuo es local porque solo utiliza \(x_i\) y \(x_j\).

Sin embargo, modificar una pose puede afectar a varias restricciones conectadas a ella.

Por tanto:

```text
residuo local
→ contribución local al coste
→ efecto global sobre la solución
```

Esta propiedad explica la estructura dispersa de Graph SLAM.

---

### 5.2.43. El residuo como función de las variables

El residuo no es un número fijo.

Es una función:

$$
e(x)
$$

Cuando cambia la estimación:

$$
x\rightarrow x+\Delta x
$$

también cambian:

$$
\hat z=h(x)
$$

$$
e=h(x)-z
$$

$$
E=e^T\Omega e
$$

La optimización busca una modificación \(\Delta x\) que reduzca el coste.

---

### 5.2.44. Linealización y jacobianos

Cuando \(h(x)\) es no lineal, se aproxima alrededor de la estimación actual:

$$
e(x+\Delta x)
\approx
e(x)+J\Delta x
$$

donde:

$$
J=
\frac{\partial e}{\partial x}
$$

El jacobiano indica la sensibilidad del residuo respecto a las variables.

Para una restricción entre dos poses suelen aparecer dos bloques:

$$
J_i=
\frac{\partial e_{ij}}{\partial x_i}
$$

$$
J_j=
\frac{\partial e_{ij}}{\partial x_j}
$$

Esta linealización será importante al estudiar mínimos cuadrados y algoritmos como Gauss-Newton.

---

### 5.2.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `02_medicion_prediccion_error.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/02_medicion_prediccion_error.py)

El ejemplo diferencia explícitamente cuatro elementos:

```text
variable estimada
medición del sensor
predicción del modelo
residuo
```

El grafo contiene dos variables de pose y una medición relativa:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

La pose `x0` queda fijada por un prior, mientras que `x1` puede modificarse.

La medición `z01` permanece constante durante toda la demostración. Cuando cambia `x1`, el programa vuelve a calcular:

```text
predicción z_hat01
residuo e01
error traslacional
error angular
coste ponderado E01
```

Los datos deterministas del ejemplo son:

```python
MEDICION_Z01 = np.array([3.0, 0.4, radians(15.0)], dtype=float)
SIGMAS_Z01 = np.array([0.18, 0.28, radians(4.0)], dtype=float)


```

Por tanto:

```text
x0 estimada       = (1.000 m, 1.000 m, 25.000°)
x1 inicial        = (4.200 m, 3.000 m, 48.000°)
medición z01      = (3.000 m, 0.400 m, 15.000°)
sigmas z01        = (0.180 m, 0.280 m, 4.000°)
```

#### Normalización angular

Los ángulos se normalizan al intervalo:

$$
[-\pi,\pi)
$$

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    return (float(angulo) + pi) % (2.0 * pi) - pi
```

Esta operación evita interpretar como grande una diferencia que atraviesa el límite entre $-\pi$ y $\pi$.

Por ejemplo:

```text
358° → -2°
```

#### Conversión de una pose a una matriz de SE(2)

Una pose plana se representa como:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

La función siguiente la convierte en una matriz homogénea:

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError("Una pose SE(2) debe contener exactamente tres valores.")

    x, y, theta = pose
    c = cos(theta)
    s = sin(theta)

    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

La matriz resultante es:

$$
T(x)=
\begin{bmatrix}
\cos\theta & -\sin\theta & p_x\\
\sin\theta & \cos\theta & p_y\\
0 & 0 & 1
\end{bmatrix}
$$

La función comprueba que la pose contenga exactamente tres valores.

#### Conversión de una matriz a una pose

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea SE(2) en una pose (x, y, theta)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener dimensiones 3x3.")

    if not np.allclose(matriz[2], np.array([0.0, 0.0, 1.0]), atol=1e-10):
        raise ValueError("La última fila no corresponde a una transformación SE(2).")

    theta = atan2(matriz[1, 0], matriz[0, 0])

    return np.array(
        [
            matriz[0, 2],
            matriz[1, 2],
            normalizar_angulo(theta),
        ],
        dtype=float,
    )
```

Esta función:

- comprueba que la matriz tenga dimensiones $3\times3$;
- valida la última fila homogénea;
- recupera la orientación mediante `atan2`;
- normaliza el ángulo obtenido.

#### Composición de poses

La composición:

$$
x_c=x_a\oplus x_b
$$

se implementa mediante multiplicación de matrices homogéneas:

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante matrices homogéneas."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

En el ejemplo se utiliza para transformar la medición local `z01` en una pose global esperada.

#### Inversa de una pose

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose plana."""

    return matriz_a_pose_se2(np.linalg.inv(pose_a_matriz_se2(pose)))
```

La inversa permite cambiar el sistema de referencia desde el que se expresa una transformación.

#### Predicción relativa

La predicción responde a la pregunta:

> Según los valores actuales de `x0` y `x1`, ¿qué transformación relativa debería haber medido el sensor?

La expresión utilizada es:

$$
\hat z_{01}=x_0^{-1}\oplus x_1
$$

```python
def calcular_prediccion_relativa(pose_i, pose_j):
    """Calcula la medición que predicen las poses actuales: xi^-1 ⊕ xj."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

Con la estimación inicial se obtiene aproximadamente:

```text
z_hat01 = (3.745 m, 0.460 m, 23.000°)
```

Esta predicción procede de las variables y del modelo. No procede directamente del sensor.

#### Pose global esperada

La medición relativa puede aplicarse sobre `x0` para obtener una pose global esperada:

$$
x_1^*=x_0\oplus z_{01}
$$

```python
def calcular_pose_esperada(pose_i, medicion_relativa):
    """Convierte la medición relativa en una pose global esperada."""

    return componer_poses_se2(pose_i, medicion_relativa)
```

El resultado del ejemplo es:

```text
x1* = (3.550 m, 2.630 m, 40.000°)
```

Deben distinguirse:

```text
z01:
transformación relativa proporcionada por el sensor

x1*:
pose global esperada al aplicar z01 sobre x0
```

#### Residuo en SE(2)

La medición y la predicción se comparan mediante:

$$
e_{01}
=
z_{01}^{-1}
\oplus
\hat z_{01}
$$

```python
def calcular_residuo_se2(medicion, prediccion):
    """Calcula el residuo geométrico z^-1 ⊕ z_hat."""

    residuo = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

El residuo inicial es aproximadamente:

```text
e01 = (0.736 m, -0.135 m, 8.000°)
```

Los componentes traslacionales están expresados en el marco geométrico de la restricción, por lo que no coinciden necesariamente con una resta directa de posiciones globales.

#### Error visual global

Para representar la diferencia de forma intuitiva se calcula también un error global entre la pose esperada y la estimada:

```python
def calcular_error_visual_global(pose_esperada, pose_estimada):
    """Calcula una diferencia global intuitiva para la representación."""

    pose_esperada = np.asarray(pose_esperada, dtype=float)
    pose_estimada = np.asarray(pose_estimada, dtype=float)

    return np.array(
        [
            pose_estimada[0] - pose_esperada[0],
            pose_estimada[1] - pose_esperada[1],
            normalizar_angulo(pose_estimada[2] - pose_esperada[2]),
        ],
        dtype=float,
    )
```

El resultado inicial es:

```text
Δx = 0.650 m
Δy = 0.370 m
Δθ = 8.000°
```

Este valor se utiliza para dibujar la flecha roja entre ambas poses.

El coste matemático, sin embargo, utiliza el residuo calculado en $SE(2)$.

#### Magnitud del error traslacional

```python
def calcular_error_traslacional(error_visual):
    """Devuelve la norma euclídea del error visual de posición."""

    error_visual = np.asarray(error_visual, dtype=float)

    if error_visual.shape != (3,):
        raise ValueError("El error visual debe tener tres componentes.")

    return float(np.linalg.norm(error_visual[:2]))
```

La función calcula:

$$
\lVert \Delta p\rVert
=
\sqrt{\Delta x^2+\Delta y^2}
$$

Para la estimación inicial:

```text
||Δp|| = 0.747851 m
```

#### Magnitud del error angular

```python
def calcular_error_angular(error_visual):
    """Devuelve la magnitud angular normalizada del error visual."""

    error_visual = np.asarray(error_visual, dtype=float)

    if error_visual.shape != (3,):
        raise ValueError("El error visual debe tener tres componentes.")

    return abs(normalizar_angulo(error_visual[2]))
```

El error angular inicial es:

```text
|Δθ| = 8.000°
```

La función normaliza primero la diferencia para respetar la periodicidad de los ángulos.

#### Matriz de covarianza

Las desviaciones estándar se convierten en una covarianza diagonal:

$$
\Sigma_{01}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

```python
def crear_covarianza(sigmas):
    """Crea una covarianza diagonal desde desviaciones estándar positivas."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")

    if not np.all(np.isfinite(sigmas)):
        raise ValueError("Las desviaciones estándar deben ser finitas.")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return np.diag(sigmas**2)
```

La función exige que las desviaciones estándar:

- formen un vector de tres componentes;
- sean finitas;
- sean estrictamente positivas.

La covarianza utilizada es aproximadamente:

```text
Σ01 =
[[0.032400, 0.000000, 0.000000],
 [0.000000, 0.078400, 0.000000],
 [0.000000, 0.000000, 0.004874]]
```

La componente angular está expresada en radianes cuadrados.

#### Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{01}=\Sigma_{01}^{-1}
$$

```python
def calcular_matriz_informacion(covarianza):
    """Calcula Ω = Σ^-1 tras validar la covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener dimensiones 3x3.")

    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")

    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")

    autovalores = np.linalg.eigvalsh(covarianza)

    if np.any(autovalores <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

Antes de invertirla se comprueba que:

- tenga dimensiones $3\times3$;
- contenga valores finitos;
- sea simétrica;
- sea definida positiva.

Para el ejemplo:

```text
diag(Ω01) ≈
(30.864198, 12.755102, 205.175397)
```

La orientación recibe un peso elevado porque su desviación estándar es pequeña.

#### Error cuadrático sin ponderar

```python
def calcular_error_cuadratico(residuo):
    """Calcula el error cuadrático sin ponderar e^T e."""

    residuo = np.asarray(residuo, dtype=float)

    if residuo.shape != (3,):
        raise ValueError("El residuo debe tener tres componentes.")

    return float(residuo.T @ residuo)
```

La expresión es:

$$
\lVert e_{01}\rVert^2
=
e_{01}^Te_{01}
$$

El resultado inicial es:

```text
||e01||² = 0.578777
```

Este valor no tiene todavía en cuenta la diferente incertidumbre de cada componente.

#### Contribución ponderada de cada componente

```python
def calcular_contribuciones_ponderadas(residuo, informacion):
    """Calcula la contribución de cada componente para una Ω diagonal."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)

    if residuo.shape != (3,) or informacion.shape != (3, 3):
        raise ValueError("Dimensiones incompatibles para calcular contribuciones.")

    if not np.allclose(informacion, np.diag(np.diag(informacion)), atol=1e-12):
        raise ValueError(
            "La descomposición por componentes requiere una matriz diagonal."
        )

    return residuo**2 * np.diag(informacion)
```

Como la matriz de información del ejemplo es diagonal, el coste puede separarse en:

$$
E_{01}
=
\Omega_xe_x^2
+
\Omega_ye_y^2
+
\Omega_\theta e_\theta^2
$$

Las contribuciones iniciales son aproximadamente:

```text
componente x       = 16.701405
componente y       = 0.231583
componente angular = 4.000000
```

Su suma produce el coste total:

```text
20.932988
```

Esta descomposición muestra que una componente pequeña puede ser importante si el sensor declara una incertidumbre muy baja.

#### Coste ponderado

```python
def calcular_error_ponderado(residuo, informacion):
    """Calcula el coste de Mahalanobis e^T Ω e."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)

    if residuo.shape != (3,) or informacion.shape != (3, 3):
        raise ValueError("Dimensiones incompatibles para calcular el coste.")

    return float(residuo.T @ informacion @ residuo)
```

El coste de Mahalanobis es:

$$
E_{01}
=
e_{01}^T
\Omega_{01}
e_{01}
$$

En la estimación inicial:

```text
E01 = 20.932988
```

En el estado compatible:

```text
E01 ≈ 0
```

#### Creación del grafo

```python
def crear_grafo_medicion_prediccion():
    """Crea dos variables de pose y una medición relativa de odometría."""

    covarianza = crear_covarianza(SIGMAS_Z01)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.DiGraph()
    graph.graph["name"] = "Variables, medición, predicción y error"
    graph.graph["convention"] = "residual = measurement^-1 ⊕ prediction"
    graph.graph["prior"] = {
        "node": "x0",
        "mean": POSE_X0.copy(),
        "fixed": True,
        "source": "referencia_global",
    }

    graph.add_node(
        "x0",
        variable_type="pose_se2",
        estimate=POSE_X0.copy(),
        fixed=True,
        label="x0",
        description="Variable de pose de origen fijada por un prior.",
    )
    graph.add_node(
        "x1",
        variable_type="pose_se2",
        estimate=POSE_X1_INICIAL.copy(),
        fixed=False,
        label="x1",
        description="Variable estimada que cambia durante la demostración.",
    )

    graph.add_edge(
        "x0",
        "x1",
        relation="medicion_relativa",
        sensor="odometria",
        measurement=MEDICION_Z01.copy(),
        frame="x0",
        sigmas=SIGMAS_Z01.copy(),
        covariance=covarianza,
        information=informacion,
        immutable_measurement=True,
    )

    return graph
```

El grafo es un `nx.DiGraph` con dos nodos.

El nodo `x0` almacena:

```text
tipo de variable = pose_se2
estimación        = POSE_X0
fixed             = True
```

El nodo `x1` almacena:

```text
tipo de variable = pose_se2
estimación        = POSE_X1_INICIAL
fixed             = False
```

La arista `x0 → x1` almacena:

```text
relation              = medicion_relativa
sensor                = odometria
measurement           = MEDICION_Z01
frame                 = x0
sigmas                = SIGMAS_Z01
covariance            = Σ01
information           = Ω01
immutable_measurement = True
```

El atributo `immutable_measurement` expresa la idea central del apartado:

> La medición queda fija; son las variables estimadas las que pueden cambiar.

#### Evaluación del modelo de medición

```python
def evaluar_modelo_medicion(graph, pose_x1):
    """Calcula predicción, residuo, incertidumbre y costes para una estimación."""

    if not graph.has_edge("x0", "x1"):
        raise ValueError("El grafo debe contener la medición dirigida x0→x1.")

    pose_x0 = np.asarray(graph.nodes["x0"]["estimate"], dtype=float)
    pose_x1 = np.asarray(pose_x1, dtype=float)
    edge = graph.edges["x0", "x1"]

    medicion = np.asarray(edge["measurement"], dtype=float)
    covarianza = np.asarray(edge["covariance"], dtype=float)
    informacion = np.asarray(edge["information"], dtype=float)
    sigmas = np.asarray(edge["sigmas"], dtype=float)

    prediccion = calcular_prediccion_relativa(pose_x0, pose_x1)
    pose_esperada = calcular_pose_esperada(pose_x0, medicion)
    residuo = calcular_residuo_se2(medicion, prediccion)
    error_visual = calcular_error_visual_global(pose_esperada, pose_x1)
    contribuciones = calcular_contribuciones_ponderadas(residuo, informacion)

    return {
        "pose_x0": pose_x0.copy(),
        "pose_x1": pose_x1.copy(),
        "pose_x1_esperada": pose_esperada,
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "residual": residuo,
        "visual_error": error_visual,
        "translation_error": calcular_error_traslacional(error_visual),
        "angular_error": calcular_error_angular(error_visual),
        "covariance": covarianza.copy(),
        "information": informacion.copy(),
        "sigmas": sigmas.copy(),
        "contributions": contribuciones,
        "unweighted_error": calcular_error_cuadratico(residuo),
        "weighted_error": calcular_error_ponderado(residuo, informacion),
    }
```

Esta función reúne todos los cálculos del apartado.

Para una estimación concreta de `x1`:

1. recupera `x0` y los atributos de la arista;
2. calcula la predicción relativa;
3. calcula la pose global esperada;
4. calcula el residuo en $SE(2)$;
5. calcula el error visual global;
6. obtiene el error traslacional;
7. obtiene el error angular;
8. calcula las contribuciones ponderadas;
9. calcula el error cuadrático;
10. calcula el coste ponderado.

La función devuelve un diccionario que mantiene claramente separados:

```text
measurement
prediction
residual
visual_error
translation_error
angular_error
covariance
information
contributions
unweighted_error
weighted_error
```

#### Interpolación entre estimaciones

```python
def interpolar_pose(pose_inicial, pose_final, alpha):
    """Interpola posición y orientación por el camino angular más corto."""

    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer al intervalo [0, 1].")

    pose_inicial = np.asarray(pose_inicial, dtype=float)
    pose_final = np.asarray(pose_final, dtype=float)

    delta_theta = normalizar_angulo(pose_final[2] - pose_inicial[2])

    return np.array(
        [
            (1.0 - alpha) * pose_inicial[0] + alpha * pose_final[0],
            (1.0 - alpha) * pose_inicial[1] + alpha * pose_final[1],
            normalizar_angulo(pose_inicial[2] + alpha * delta_theta),
        ],
        dtype=float,
    )
```

La traslación se interpola linealmente.

La orientación sigue el camino angular normalizado más corto.

Esto permite modificar progresivamente `x1` sin provocar saltos artificiales en el ángulo.

#### Estimaciones de comparación

```python
def crear_estimaciones_comparacion(pose_inicial, pose_esperada):
    """Crea cuatro estimaciones para comparar predicción y residuo."""

    alphas = (0.0, 0.38, 0.72, 1.0)
    labels = (
        "A · estimación inicial",
        "B · estimación intermedia",
        "C · estimación cercana",
        "D · estimación compatible",
    )

    return [
        {
            "label": label,
            "alpha": alpha,
            "pose": interpolar_pose(pose_inicial, pose_esperada, alpha),
        }
        for label, alpha in zip(labels, alphas)
    ]
```

El programa crea cuatro estados principales:

```text
A · estimación inicial
B · estimación intermedia
C · estimación cercana
D · estimación compatible
```

Para cada estado se vuelve a ejecutar `evaluar_modelo_medicion()`.

La medición no cambia, pero sí cambian:

```text
x1
z_hat01
e01
E01
```

#### Recalculado durante la corrección

La parte central del experimento modifica `x1` en varios pasos:

```python
for index in range(1, correction_steps + 1):
    alpha = index / correction_steps
    current_pose = interpolar_pose(
        POSE_X1_INICIAL,
        expected_pose,
        alpha,
    )
    evaluation = evaluar_modelo_medicion(
        graph,
        current_pose,
    )

    add(
        evaluation,
        "correction",
        (
            f"Cambio de la variable x1: paso {index}/{correction_steps}. "
            "La medición sigue fija y el coste disminuye."
        ),
        correction_alpha=alpha,
        show_measurement=True,
        show_prediction=True,
        show_residual=True,
        show_cost=True,
    )
```

En cada paso se calcula una nueva estimación y se evalúa nuevamente el modelo.

El proceso conceptual es:

```text
x1 cambia
→ cambia h(x0, x1)
→ cambia z_hat01
→ cambia e01
→ cambia E01
```

#### Validación de las transformaciones

```python
def validar_transformaciones():
    """Comprueba composición, inversión, marcos locales y wrap angular."""

    identity = np.zeros(3, dtype=float)
    test_pose = np.array([2.0, -1.0, radians(37.0)], dtype=float)

    if not np.allclose(componer_poses_se2(identity, test_pose), test_pose):
        raise ValueError("La identidad por la izquierda no se cumple.")

    if not np.allclose(componer_poses_se2(test_pose, identity), test_pose):
        raise ValueError("La identidad por la derecha no se cumple.")

    inverse_composition = componer_poses_se2(
        test_pose,
        invertir_pose_se2(test_pose),
    )

    if not np.allclose(inverse_composition, identity, atol=1e-10):
        raise ValueError("La pose compuesta con su inversa no da la identidad.")

    if not np.isclose(degrees(normalizar_angulo(radians(358.0))), -2.0):
        raise ValueError("La normalización de 358° debe producir -2°.")

    recovered = matriz_a_pose_se2(pose_a_matriz_se2(test_pose))

    if not np.allclose(recovered, test_pose, atol=1e-10):
        raise ValueError("La conversión pose↔matriz no es reversible.")
```

Se comprueba que:

- la pose identidad funcione por ambos lados;
- una pose compuesta con su inversa produzca la identidad;
- `358°` se normalice como `-2°`;
- la conversión pose → matriz → pose sea reversible.

#### Validación del grafo

```python
def validar_grafo(graph):
    """Valida variables, medición, marco, covarianza e información."""

    if not isinstance(graph, nx.DiGraph):
        raise TypeError("El ejemplo debe utilizar un nx.DiGraph.")

    if set(graph.nodes()) != {"x0", "x1"}:
        raise ValueError("El grafo debe contener exactamente x0 y x1.")

    if not graph.has_edge("x0", "x1"):
        raise ValueError("Debe existir la medición dirigida x0→x1.")

    if not graph.nodes["x0"].get("fixed", False):
        raise ValueError("x0 debe estar fijada por un prior.")

    if graph.nodes["x1"].get("fixed", False):
        raise ValueError("x1 debe ser una variable modificable.")

    edge = graph.edges["x0", "x1"]

    required = {
        "measurement",
        "frame",
        "sensor",
        "sigmas",
        "covariance",
        "information",
        "immutable_measurement",
    }
    missing = required.difference(edge)

    if missing:
        raise ValueError(f"Faltan atributos de la medición: {sorted(missing)}")

    if edge["frame"] != "x0":
        raise ValueError("La medición debe estar expresada en el marco x0.")

    if not edge["immutable_measurement"]:
        raise ValueError("La medición debe permanecer fija durante el ejemplo.")

    covariance = np.asarray(edge["covariance"], dtype=float)
    information = np.asarray(edge["information"], dtype=float)

    if not np.allclose(covariance @ information, np.eye(3), atol=1e-10):
        raise ValueError("ΣΩ debe ser aproximadamente la identidad.")
```

La función exige:

- un `nx.DiGraph`;
- exactamente los nodos `x0` y `x1`;
- la arista dirigida `x0 → x1`;
- `x0` fija;
- `x1` modificable;
- medición, marco, sensor, sigmas, covarianza e información;
- una medición marcada como inmutable;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba la diferencia conceptual y la reducción del coste."""

    initial = result["initial"]
    final = result["final"]
    expected = result["expected_pose"]
    edge = graph.edges["x0", "x1"]

    measurement_before = np.asarray(edge["measurement"], dtype=float).copy()

    if initial["weighted_error"] <= 0.0:
        raise ValueError("El coste inicial debe ser positivo.")

    if initial["translation_error"] <= 0.0:
        raise ValueError("Debe existir un error traslacional visible.")

    if initial["angular_error"] <= 0.0:
        raise ValueError("Debe existir un error angular visible.")

    if np.allclose(initial["measurement"], initial["prediction"]):
        raise ValueError("Medición y predicción iniciales deben ser distintas.")

    if not np.allclose(final["measurement"], final["prediction"], atol=1e-10):
        raise ValueError("Medición y predicción finales deben coincidir.")

    if not np.allclose(final["residual"], np.zeros(3), atol=1e-10):
        raise ValueError("El residuo final debe ser aproximadamente cero.")

    if final["weighted_error"] > 1e-16:
        raise ValueError("El coste final debe ser aproximadamente cero.")

    if initial["weighted_error"] <= final["weighted_error"]:
        raise ValueError("La corrección debe reducir estrictamente el coste.")

    if not np.isclose(
        np.sum(initial["contributions"]),
        initial["weighted_error"],
        atol=1e-10,
    ):
        raise ValueError("Las contribuciones no suman el coste ponderado.")

    if len(result["states"]) < 50:
        raise ValueError("La animación debe contener al menos 50 estados.")

    measurement_after = np.asarray(edge["measurement"], dtype=float)

    if not np.array_equal(measurement_before, measurement_after):
        raise ValueError("La medición cambió durante la generación de estados.")

    graph.nodes["x1"]["initial_estimate"] = POSE_X1_INICIAL.copy()
    graph.nodes["x1"]["estimate"] = expected.copy()
    graph.nodes["x1"]["final_estimate"] = expected.copy()

    edge["initial_prediction"] = initial["prediction"].copy()
    edge["initial_residual"] = initial["residual"].copy()
    edge["initial_weighted_error"] = initial["weighted_error"]
    edge["final_prediction"] = final["prediction"].copy()
    edge["final_residual"] = final["residual"].copy()
    edge["final_weighted_error"] = final["weighted_error"]
```

La validación final comprueba que:

- el coste inicial sea positivo;
- exista un error traslacional visible;
- exista un error angular visible;
- medición y predicción iniciales sean diferentes;
- medición y predicción finales coincidan;
- el residuo final sea aproximadamente cero;
- el coste final sea aproximadamente cero;
- la corrección reduzca estrictamente el coste;
- las contribuciones individuales sumen el coste total;
- existan al menos 50 estados didácticos;
- la medición no cambie al generar esos estados.

Los principales resultados son:

| Magnitud | Valor |
|---|---:|
| Variables de pose | 2 |
| Mediciones relativas | 1 |
| Prior | 1 |
| Estados de la demostración | 57 |
| Pose inicial `x1` | `(4.200 m, 3.000 m, 48.000°)` |
| Pose esperada `x1*` | `(3.550 m, 2.630 m, 40.000°)` |
| Predicción inicial | `(3.745 m, 0.460 m, 23.000°)` |
| Residuo inicial | `(0.736 m, -0.135 m, 8.000°)` |
| Error visual traslacional | `0.747851 m` |
| Error visual angular | `8.000°` |
| Error sin ponderar | `0.578777` |
| Coste ponderado inicial | `20.932988` |
| Coste ponderado final | `≈ 0` |

---

### 5.2.46. Resultado visual

![Variables, medición, predicción y error](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/02_medicion_prediccion_error.png)

La imagen muestra el estado final de la demostración y resume la relación entre variables, medición, predicción y residuo.

En el panel geométrico central aparecen:

- `x0`, que permanece fijada;
- la posición inicial histórica de `x1`, dibujada con línea discontinua;
- la estimación final de `x1`;
- la pose esperada producida por la medición;
- la flecha verde de la medición `z01`;
- la flecha morada de la predicción `z_hat01`;
- la elipse asociada a la incertidumbre.

En el estado final, la medición y la predicción se superponen porque:

```text
x1 = x0 ⊕ z01
```

Por tanto:

```text
z_hat01 ≈ z01
e01 ≈ 0
E01 ≈ 0
```

El panel derecho muestra dos representaciones complementarias.

La primera es el grafo:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

La segunda es el flujo de cálculo:

```text
variables
→ modelo
→ predicción
→ comparación con la medición
→ residuo
→ ponderación
→ coste
```

Las tarjetas inferiores permiten comparar directamente:

- el valor actual de `x1`;
- la medición fija;
- la predicción calculada;
- el residuo;
- el coste ponderado.

La imagen conserva también el coste inicial para recordar que el estado final procede de una estimación que inicialmente no era compatible con la medición.

---

### 5.2.47. Vídeo o demostración visual

[02_medicion_prediccion_error.webm](https://github.com/user-attachments/assets/5467403f-bef3-4da7-b191-ae0f7809e60d)

El vídeo recoge la demostración completa desde la aparición de las variables hasta la transición hacia Pose Graph SLAM.

La animación comienza presentando `x0` y `x1` como variables estimadas.

A continuación aparece la medición fija del sensor:

```text
z01 = (3.000 m, 0.400 m, 15.000°)
```

Se destaca que esta medición está expresada en los ejes locales de `x0`, cuya orientación es `25°`. Por ello, el desplazamiento relativo debe rotarse para obtener una pose global esperada.

Después se calcula:


$$
x_1^*=x_0\oplus z_{01}
$$


y se muestra la diferencia entre:

```text
medición z01:
dato registrado por el sensor

predicción z_hat01:
valor calculado por h(x0, x1)
```

La predicción se obtiene mediante:


$$
\hat z_{01}
=
x_0^{-1}
\oplus
x_1
$$


La animación muestra progresivamente:

1. las dos variables estimadas;
2. la diferencia entre estado físico y estimación;
3. la medición fija del sensor;
4. el sistema local de `x0`;
5. la transformación de la medida al sistema global;
6. la pose esperada `x1*`;
7. la función de predicción;
8. la flecha de predicción;
9. la comparación entre medición y predicción;
10. el error visual de traslación;
11. el error angular;
12. la normalización de ángulos;
13. el residuo matemático en $SE(2)$;
14. la covarianza;
15. la matriz de información;
16. las contribuciones individuales al coste;
17. cuatro estimaciones comparativas;
18. la corrección progresiva de `x1`;
19. el estado compatible;
20. la transición hacia un grafo con muchas mediciones.

Durante la fase principal, la medición verde permanece inmóvil.

La variable `x1` cambia desde:

```text
x1 inicial = (4.200 m, 3.000 m, 48.000°)
```

hasta:

```text
x1 final = (3.550 m, 2.630 m, 40.000°)
```

En cada fotograma se recalculan:

```text
z_hat01
e01
||Δp||
|Δθ|
E01
```

El coste ponderado disminuye desde:

```text
E01 = 20.932988
```

hasta un valor aproximadamente nulo.

La animación insiste en la diferencia conceptual:

```text
sensor → medición fija

variables + modelo → predicción variable

medición frente a predicción → residuo

residuo + información → coste
```

El vídeo termina mostrando que Pose Graph SLAM repite este mismo proceso para muchas aristas:

$$
F(x)
=
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

Cada medición produce su propia predicción y su propio residuo. La optimización posterior buscará el conjunto de variables que reduzca la suma de todos esos costes.

---

### 5.2.48. Resumen rápido

- Una variable representa una cantidad desconocida.
- El algoritmo mantiene una estimación de esa variable.
- El estado verdadero suele ser desconocido.
- Una medición es un dato producido por un sensor.
- Una medición contiene ruido e incertidumbre.
- La predicción se calcula aplicando un modelo a las variables actuales.
- Medición y predicción deben expresarse en espacios compatibles.
- En una pose relativa, la predicción es \(x_i^{-1}\oplus x_j\).
- Una medición relativa puede producir una pose global esperada.
- La pose esperada no es lo mismo que la medición.
- El residuo compara predicción y medición.
- El signo del residuo depende de la convención elegida.
- En \(SE(2)\) deben utilizarse composición e inversión.
- El error angular debe normalizarse.
- El residuo no es necesariamente el error verdadero del estado.
- Un residuo puede ser escalar o vectorial.
- Las componentes pueden tener unidades distintas.
- La covarianza representa incertidumbre.
- La matriz de información es la inversa de la covarianza.
- El coste ponderado es \(e^T\Omega e\).
- Varias mediciones producen varios residuos.
- El coste global suma sus contribuciones.
- Las mediciones ruidosas pueden ser incompatibles.
- La optimización busca un compromiso ponderado.
- Los jacobianos indican cómo cambia el residuo al cambiar las variables.

---

### 5.2.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce la arista como medición, incertidumbre y función de error |
| Función de coste | Utiliza los residuos individuales para construir un objetivo global |
| Mínimos cuadrados | Busca las variables que minimizan la suma de errores cuadrados |
| Mínimos cuadrados ponderados | Añade la matriz de información de cada medición |
| Gauss-Newton | Linealiza los residuos y calcula una corrección iterativa |
| Levenberg–Marquardt | Añade amortiguamiento para mejorar la estabilidad |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Aplica variables de pose, mediciones relativas, predicciones y residuos a una trayectoria completa |
| Odometría | Produce mediciones relativas entre poses consecutivas |
| Cierres de ciclo | Añaden mediciones entre poses alejadas temporalmente |
| Fusión sensorial | Combina mediciones con incertidumbres diferentes |
| Calibración | Estima parámetros a partir de residuos entre observaciones y predicciones |

---

### 5.2.50. Siguiente lectura recomendada

Después de distinguir variables, mediciones, predicciones y residuos, el siguiente paso es estudiar cómo se combinan matemáticamente.

La continuidad natural es:

```text
variable
→ predicción
→ medición
→ residuo
→ coste individual
→ coste global
→ minimización
```

Lecturas recomendadas:

1. **Función de coste**  
   Para convertir cada residuo en una contribución escalar y sumar todas las restricciones.

2. **Mínimos cuadrados y mínimos cuadrados ponderados**  
   Para comprender por qué se minimizan residuos al cuadrado y cómo interviene la incertidumbre.

3. **Gauss-Newton y Levenberg–Marquardt**  
   Para calcular correcciones iterativas de las variables.

4. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para aplicar estas ideas a una trayectoria completa con odometría y cierres de ciclo.

> **Idea de continuidad:**  
> En este apartado se ha calculado el residuo de una medición. El siguiente paso consiste en reunir todos los residuos del grafo y encontrar las variables que minimizan su coste total.

---

<a id="5-3-funciones-de-coste-y-minimos-cuadrados"></a>

## 5.3. Funciones de coste y mínimos cuadrados

En los apartados anteriores se distinguieron:

```text
variables estimadas
mediciones
predicciones
residuos
```

El siguiente paso consiste en convertir todos esos residuos en un único valor que permita comparar diferentes estimaciones.

Ese valor recibe el nombre de **función de coste**, **función objetivo** o **función de error**.

```text
variables actuales
        ↓
predicciones
        ↓
residuos
        ↓
coste de cada medición
        ↓
coste total
```

Optimizar significa buscar los valores de las variables que hacen que ese coste sea lo más pequeño posible.

En mínimos cuadrados, cada residuo se eleva al cuadrado y se suman todas las contribuciones:

$$
F(x)=\sum_{k=1}^{m}e_k(x)^2
$$

En un problema ponderado:

$$
F(x)=\sum_{k=1}^{m}e_k(x)^T\Omega_k e_k(x)
$$

En Graph SLAM, cada arista aporta un término al coste total. El optimizador modifica las poses hasta encontrar una configuración que reduzca la incompatibilidad global entre todas las mediciones.

```mermaid
flowchart LR
    A["Variables x"]
    B["Predicciones hₖ(x)"]
    C["Residuos eₖ(x)"]
    D["Costes locales"]
    E["Coste total F(x)"]
    F["Mínimo"]
    G["Estimación optimizada"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G -. nueva estimación .-> A

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam"
```

---

### 5.3.1. Idea central

La idea principal puede resumirse así:

```text
Un residuo indica cuánto se incumple una medición.

Una función de coste reúne uno o varios residuos
en un valor escalar.

Optimizar consiste en minimizar ese valor.
```

Para una sola variable \(x\) y una medición \(z\):

$$
e(x)=x-z
$$

Una función de coste sencilla es:

$$
F(x)=e(x)^2
$$

Por tanto:

$$
F(x)=(x-z)^2
$$

La gráfica es una parábola cuyo mínimo se encuentra en:

$$
x=z
$$

porque en ese punto:

$$
e(x)=0
$$

y:

$$
F(x)=0
$$

---

### 5.3.2. Del residuo al coste

Un residuo puede ser:

- negativo;
- positivo;
- escalar;
- vectorial;
- expresado en distintas unidades.

Por ejemplo:

```text
e₁ = -0.4
e₂ =  0.3
```

Si se sumaran directamente:

$$
e_1+e_2=-0.1
$$

los errores podrían cancelarse aunque ambos fueran distintos de cero.

Por ello se utiliza normalmente una transformación no negativa, como el cuadrado:

$$
e_1^2+e_2^2
$$

En el ejemplo:

$$
(-0.4)^2+(0.3)^2=0.25
$$

El coste ya no puede reducirse mediante una cancelación de signos.

---

### 5.3.3. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir una función de coste;
2. distinguir residuo y coste;
3. explicar por qué se utilizan errores al cuadrado;
4. construir el coste de una medición;
5. sumar costes de varias mediciones;
6. interpretar la gráfica de una función de coste;
7. identificar un mínimo;
8. distinguir mínimo local y mínimo global;
9. reconocer una función convexa;
10. calcular el mínimo de una parábola sencilla;
11. comprender por qué la media minimiza la suma de cuadrados;
12. interpretar los mínimos cuadrados ponderados;
13. relacionar covarianza, información y peso;
14. escribir el coste de Mahalanobis;
15. expresar un problema lineal de mínimos cuadrados;
16. reconocer un sistema sobredeterminado;
17. interpretar las ecuaciones normales;
18. distinguir mínimos cuadrados lineales y no lineales;
19. comprender la importancia de la estimación inicial;
20. interpretar gradiente y curvatura;
21. reconocer la idea de Gauss-Newton;
22. reconocer la idea de Levenberg–Marquardt;
23. comprender el efecto de los outliers;
24. relacionar la función de coste con Graph SLAM.

---

### 5.3.4. Función objetivo

Una función objetivo asigna un valor escalar a cada posible solución:

$$
F:\mathbb{R}^{n}\rightarrow\mathbb{R}
$$

Esto significa que recibe un vector de variables:

$$
x=
\begin{bmatrix}
x_1\\
x_2\\
\vdots\\
x_n
\end{bmatrix}
$$

y devuelve un único valor:

$$
F(x)
$$

Ese valor permite comparar dos estimaciones:

```text
F(xᵃ) < F(xᵇ)
```

indica que, según el criterio definido, \(x^a\) es una solución mejor que \(x^b\).

La función no tiene por qué representar una magnitud física directa. Es una medida matemática de incompatibilidad.

---

### 5.3.5. Residuo y coste no son lo mismo

Conviene separar ambos conceptos.

#### Residuo

$$
e_k(x)=h_k(x)-z_k
$$

Mide la diferencia entre:

- la predicción del modelo;
- la medición observada.

#### Coste local

$$
F_k(x)=e_k(x)^2
$$

o, en forma ponderada:

$$
F_k(x)=e_k(x)^T\Omega_k e_k(x)
$$

#### Coste total

$$
F(x)=\sum_{k=1}^{m}F_k(x)
$$

Por tanto:

```text
residuo:
puede ser un número o un vector

coste:
siempre se convierte en un escalar
```

---

### 5.3.6. Por qué elevar al cuadrado

El cuadrado tiene varias propiedades útiles:

1. convierte residuos positivos y negativos en contribuciones no negativas;
2. evita la cancelación entre errores de signos opuestos;
3. penaliza más los errores grandes;
4. es diferenciable;
5. conduce a soluciones analíticas en muchos problemas lineales;
6. tiene una interpretación probabilística bajo ruido gaussiano.

Para dos residuos:

```text
e₁ = 0.2
e₂ = 1.0
```

sus contribuciones son:

```text
e₁² = 0.04
e₂² = 1.00
```

El segundo residuo es cinco veces mayor, pero su coste cuadrático es veinticinco veces mayor.

---

### 5.3.7. Una sola medición

Supongamos que se desea estimar una posición escalar \(x\).

El sensor mide:

$$
z=4
$$

El residuo es:

$$
e(x)=x-4
$$

El coste es:

$$
F(x)=(x-4)^2
$$

Algunos valores son:

| \(x\) | Residuo \(e(x)\) | Coste \(F(x)\) |
|---:|---:|---:|
| 1 | -3 | 9 |
| 3 | -1 | 1 |
| 4 | 0 | 0 |
| 5 | 1 | 1 |
| 7 | 3 | 9 |

La función es simétrica respecto a \(x=4\).

---

### 5.3.8. Forma de la parábola

La función:

$$
F(x)=(x-z)^2
$$

es una parábola.

Sus propiedades son:

```text
centro del mínimo: x = z
coste mínimo:      0
pendiente:         negativa a la izquierda
pendiente:         positiva a la derecha
curvatura:         constante
```

La estimación puede verse como un punto que se desplaza sobre la curva.

```text
lejos del mínimo
→ coste alto

cerca del mínimo
→ coste bajo

en el mínimo
→ residuo cero
```

---

### 5.3.9. Derivada de una función de coste sencilla

Para localizar el mínimo se puede calcular la derivada:

$$
F(x)=(x-z)^2
$$

$$
\frac{dF}{dx}=2(x-z)
$$

En un punto estacionario:

$$
\frac{dF}{dx}=0
$$

Por tanto:

$$
2(x-z)=0
$$

y:

$$
x=z
$$

La segunda derivada es:

$$
\frac{d^2F}{dx^2}=2
$$

Como es positiva, el punto estacionario es un mínimo.

---

### 5.3.10. Varias mediciones de una misma variable

Supongamos varias mediciones:

$$
z_1,z_2,\ldots,z_m
$$

Cada medición produce un residuo:

$$
e_k(x)=x-z_k
$$

La función de coste es:

$$
F(x)=\sum_{k=1}^{m}(x-z_k)^2
$$

La solución ya no puede hacer que todos los residuos sean cero cuando las mediciones son diferentes.

El optimizador busca un compromiso.

---

### 5.3.11. Ejemplo con tres mediciones

Consideremos:

$$
z_1=2
$$

$$
z_2=4
$$

$$
z_3=6
$$

La función de coste es:

$$
F(x)=(x-2)^2+(x-4)^2+(x-6)^2
$$

Algunos valores:

| \(x\) | \(F(x)\) |
|---:|---:|
| 2 | 20 |
| 3 | 11 |
| 4 | 8 |
| 5 | 11 |
| 6 | 20 |

El mínimo se encuentra en:

$$
x=4
$$

Aunque ninguna regla obligaba a elegir literalmente una de las mediciones, en este ejemplo el promedio coincide con la medición central.

---

### 5.3.12. La media como solución de mínimos cuadrados

Para:

$$
F(x)=\sum_{k=1}^{m}(x-z_k)^2
$$

la derivada es:

$$
\frac{dF}{dx}
=
2\sum_{k=1}^{m}(x-z_k)
$$

En el mínimo:

$$
\sum_{k=1}^{m}(x-z_k)=0
$$

Por tanto:

$$
mx-\sum_{k=1}^{m}z_k=0
$$

y:

$$
x^*=
\frac{1}{m}
\sum_{k=1}^{m}z_k
$$

La media aritmética es la estimación que minimiza la suma de errores cuadrados cuando todas las mediciones tienen el mismo peso.

---

### 5.3.13. Interpretación del compromiso

Supongamos:

```text
z₁ = 3.0
z₂ = 3.2
z₃ = 4.0
```

No existe un valor de \(x\) que haga simultáneamente:

```text
x = 3.0
x = 3.2
x = 4.0
```

La solución de mínimos cuadrados es:

$$
x^*=
\frac{3.0+3.2+4.0}{3}
=
3.4
$$

Los residuos son:

```text
0.4
0.2
-0.6
```

No son todos cero, pero la suma de sus cuadrados es mínima.

---

### 5.3.14. Costes locales y coste total

Cada medición produce su propia parábola:

$$
F_k(x)=(x-z_k)^2
$$

El coste total es la suma vertical de todas ellas:

$$
F(x)=F_1(x)+F_2(x)+\cdots+F_m(x)
$$

En una gráfica pueden dibujarse:

- curvas finas para los costes individuales;
- una curva gruesa para el coste total;
- una línea vertical en el mínimo;
- puntos indicando las mediciones.

Esta representación permite ver cómo cada observación influye en la solución.

---

### 5.3.15. Mínimo global

Un mínimo global \(x^*\) cumple:

$$
F(x^*)\leq F(x)
$$

para cualquier valor permitido de \(x\).

En una parábola cuadrática convexa solo existe un mínimo global.

```text
ningún otro punto de la curva
tiene un coste inferior
```

En mínimos cuadrados lineales con matriz de rango adecuado, el problema suele tener una estructura bien comportada.

---

### 5.3.16. Mínimo local

Un mínimo local es mejor que los puntos cercanos, pero no necesariamente mejor que todos los puntos de la función.

Conceptualmente:

```text
mínimo local:
fondo de un valle concreto

mínimo global:
punto más bajo de toda la superficie
```

En funciones no lineales pueden existir varios valles.

Un algoritmo iterativo puede converger a uno diferente dependiendo de:

- la estimación inicial;
- el método empleado;
- la geometría del problema;
- el ruido;
- la presencia de outliers.

---

### 5.3.17. Convexidad

Una función convexa tiene una forma sin valles falsos.

Para una variable, intuitivamente:

```text
el segmento que une dos puntos de la gráfica
queda por encima de la función
```

Una función cuadrática:

$$
F(x)=ax^2+bx+c
$$

es estrictamente convexa cuando:

$$
a>0
$$

En ese caso existe un único mínimo global.

La convexidad simplifica enormemente la optimización.

---

### 5.3.18. Funciones no convexas

Una función no convexa puede contener:

- varios mínimos locales;
- zonas planas;
- máximos;
- puntos de silla;
- regiones con curvaturas muy diferentes.

En robótica, la no linealidad puede aparecer debido a:

- orientaciones;
- composición de transformaciones;
- proyecciones de cámara;
- correspondencias ambiguas;
- modelos de sensores;
- cierres de ciclo incorrectos.

Por ello Graph SLAM suele resolverse mediante métodos iterativos locales.

---

### 5.3.19. Mínimos cuadrados ponderados

No todas las mediciones tienen la misma precisión.

Para residuos escalares se puede utilizar:

$$
F(x)=
\sum_{k=1}^{m}
w_k e_k(x)^2
$$

donde:

$$
w_k>0
$$

Una medición con peso grande influye más en la solución.

Si el peso procede de una varianza:

$$
w_k=\frac{1}{\sigma_k^2}
$$

entonces una medición precisa tiene mayor peso.

---

### 5.3.20. Media ponderada

Para:

$$
F(x)=
\sum_{k=1}^{m}
w_k(x-z_k)^2
$$

la solución es:

$$
x^*=
\frac{\sum_{k=1}^{m}w_kz_k}
{\sum_{k=1}^{m}w_k}
$$

Este valor es la media ponderada.

Las mediciones con mayor información desplazan más el mínimo hacia su valor.

---

### 5.3.21. Ejemplo de media ponderada

Supongamos:

```text
z₁ = 2.0
w₁ = 9

z₂ = 5.0
w₂ = 1
```

La media no ponderada sería:

$$
\frac{2.0+5.0}{2}=3.5
$$

La media ponderada es:

$$
x^*=
\frac{9\cdot2.0+1\cdot5.0}{9+1}
=
2.3
$$

La solución queda mucho más cerca de \(2.0\), porque la primera medición tiene nueve veces más peso.

---

### 5.3.22. Covarianza e información

Para un residuo vectorial:

$$
e_k=
\begin{bmatrix}
e_{k,1}\\
e_{k,2}\\
\vdots
\end{bmatrix}
$$

la incertidumbre se representa mediante una covarianza:

$$
\Sigma_k
$$

La matriz de información es:

$$
\Omega_k=\Sigma_k^{-1}
$$

El coste local ponderado es:

$$
F_k(x)=e_k(x)^T\Omega_ke_k(x)
$$

Esta expresión considera:

- escalas diferentes;
- unidades diferentes;
- precisiones diferentes;
- correlaciones entre componentes.

---

### 5.3.23. Distancia de Mahalanobis

La expresión:

$$
e^T\Omega e
$$

se interpreta como una distancia de Mahalanobis al cuadrado.

A diferencia de la norma euclídea:

$$
e^Te
$$

la distancia de Mahalanobis mide el residuo respecto a la incertidumbre.

```text
mismo residuo geométrico
+
sensor preciso
→ coste alto

mismo residuo geométrico
+
sensor incierto
→ coste menor
```

Esto evita tratar todas las direcciones y todos los sensores como igualmente fiables.

---

### 5.3.24. Función de coste de un grafo

En un grafo de restricciones, cada arista aporta un coste local.

Para una arista entre \(x_i\) y \(x_j\):

$$
F_{ij}(x_i,x_j)
=
e_{ij}(x_i,x_j)^T
\Omega_{ij}
e_{ij}(x_i,x_j)
$$

El coste global es:

$$
F(x)=
\sum_{(i,j)\in E}
F_{ij}(x_i,x_j)
$$

donde \(x\) contiene todas las variables del grafo.

---

### 5.3.25. Interpretación por aristas

Conceptualmente:

```text
arista 0→1:
aporta F₀₁

arista 1→2:
aporta F₁₂

arista 2→3:
aporta F₂₃

cierre 3→0:
aporta F₃₀

prior sobre x₀:
aporta F₀
```

Por tanto:

$$
F(x)=
F_0+
F_{01}+
F_{12}+
F_{23}+
F_{30}
$$

Una pose puede participar en varios términos porque está conectada a varias aristas.

---

### 5.3.26. Coste en Pose Graph SLAM

Para una medición relativa:

$$
z_{ij}
$$

la predicción es:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

El residuo puede escribirse como:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\hat z_{ij}
$$

y su contribución:

$$
F_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Pose Graph SLAM busca:

$$
x^*
=
\underset{x}{\operatorname{arg\,min}}
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

---

### 5.3.27. El coste no indica directamente dónde mover la variable

El valor de la función de coste permite saber si una estimación es mejor o peor.

Sin embargo, por sí solo no indica la dirección exacta de actualización.

Para decidir cómo cambiar las variables se utilizan:

- derivadas;
- gradientes;
- jacobianos;
- Hessianas;
- aproximaciones locales.

En una dimensión, la pendiente indica hacia qué lado disminuye la función.

---

### 5.3.28. Gradiente

Para varias variables, la derivada se generaliza mediante el gradiente:

$$
\nabla F(x)=
\begin{bmatrix}
\frac{\partial F}{\partial x_1}\\
\frac{\partial F}{\partial x_2}\\
\vdots\\
\frac{\partial F}{\partial x_n}
\end{bmatrix}
$$

El gradiente apunta hacia la dirección de mayor crecimiento local.

Por ello, una actualización de descenso puede utilizar:

$$
x_{\text{nuevo}}
=
x_{\text{actual}}
-
\alpha\nabla F(x_{\text{actual}})
$$

donde \(\alpha\) es el tamaño del paso.

---

### 5.3.29. Interpretación de la pendiente

En una función unidimensional:

```text
derivada negativa:
el coste disminuye al aumentar x

derivada positiva:
el coste disminuye al reducir x

derivada cero:
posible mínimo, máximo o punto plano
```

Para una parábola convexa:

$$
F(x)=(x-z)^2
$$

la derivada:

$$
2(x-z)
$$

apunta siempre hacia el mínimo.

---

### 5.3.30. Curvatura y segunda derivada

La segunda derivada describe la curvatura:

$$
\frac{d^2F}{dx^2}
$$

En varias variables se utiliza la matriz Hessiana:

$$
H(x)=
\nabla^2F(x)
$$

La curvatura indica cuánto cambia la pendiente.

Una función muy curvada puede necesitar pasos pequeños.

Una función casi plana puede producir movimientos lentos o poco determinados.

---

### 5.3.31. Mínimos cuadrados lineales

Un modelo lineal puede escribirse como:

$$
Ax\approx b
$$

El residuo es:

$$
e(x)=Ax-b
$$

La función de coste es:

$$
F(x)=
\lVert Ax-b\rVert^2
$$

El objetivo es encontrar:

$$
x^*
=
\underset{x}{\operatorname{arg\,min}}
\lVert Ax-b\rVert^2
$$

---

### 5.3.32. Sistema sobredeterminado

Un sistema es sobredeterminado cuando contiene más ecuaciones que incógnitas.

Por ejemplo:

$$
\begin{aligned}
x &\approx 2.9\\
x &\approx 3.1\\
x &\approx 3.4
\end{aligned}
$$

No suele existir una solución que satisfaga exactamente todas las ecuaciones.

Los mínimos cuadrados encuentran la solución con menor residuo total.

Este tipo de situación es habitual cuando existen muchas observaciones ruidosas de pocas variables.

---

### 5.3.33. Ecuaciones normales

Para:

$$
F(x)=\lVert Ax-b\rVert^2
$$

el gradiente es:

$$
\nabla F(x)=2A^T(Ax-b)
$$

En el mínimo:

$$
A^T(Ax-b)=0
$$

Por tanto:

$$
A^TAx=A^Tb
$$

Estas son las ecuaciones normales.

Cuando \(A^TA\) es invertible:

$$
x^*=
(A^TA)^{-1}A^Tb
$$

En implementaciones numéricas grandes no siempre se calcula la inversa explícita.

---

### 5.3.34. Interpretación geométrica del problema lineal

El vector:

$$
Ax
$$

pertenece al espacio generado por las columnas de \(A\).

La solución de mínimos cuadrados hace que \(Ax\) sea la proyección de \(b\) sobre ese espacio.

En el mínimo, el residuo:

$$
r=Ax-b
$$

es ortogonal a las columnas de \(A\):

$$
A^Tr=0
$$

Esta es otra interpretación de las ecuaciones normales.

---

### 5.3.35. Mínimos cuadrados ponderados en forma matricial

Con una matriz de información global \(W\):

$$
F(x)=
(Ax-b)^TW(Ax-b)
$$

La condición de primer orden es:

$$
A^TW(Ax-b)=0
$$

y las ecuaciones normales ponderadas son:

$$
A^TWAx=A^TWb
$$

La matriz \(W\) aumenta o reduce la influencia de cada ecuación.

---

### 5.3.36. Mínimos cuadrados no lineales

En un problema no lineal:

$$
e(x)\neq Ax-b
$$

La función puede ser:

$$
F(x)=
\sum_{k=1}^{m}
e_k(x)^T\Omega_ke_k(x)
$$

pero los residuos dependen de forma no lineal de las variables.

Ejemplos:

- composición de poses;
- rotaciones;
- distancia a landmarks;
- proyección de puntos en cámaras;
- calibración de sensores.

No suele existir una fórmula cerrada directa para el mínimo.

---

### 5.3.37. Linealización local

Alrededor de una estimación actual \(x\), el residuo puede aproximarse como:

$$
e(x+\Delta x)
\approx
e(x)+J\Delta x
$$

donde:

$$
J=
\frac{\partial e}{\partial x}
$$

es el jacobiano.

La función no lineal se sustituye temporalmente por un problema lineal en la corrección \(\Delta x\).

Después:

```text
se calcula Δx
se actualiza x
se vuelven a calcular los residuos
se repite
```

---

### 5.3.38. Idea de Gauss-Newton

Gauss-Newton utiliza la aproximación:

$$
H\approx J^T\Omega J
$$

y el vector:

$$
g=J^T\Omega e
$$

La corrección se obtiene resolviendo:

$$
H\Delta x=-g
$$

Después:

$$
x\leftarrow x+\Delta x
$$

El proceso continúa hasta que el coste o la actualización dejan de cambiar significativamente.

---

### 5.3.39. Idea de Levenberg–Marquardt

Levenberg–Marquardt añade amortiguamiento:

$$
(H+\lambda I)\Delta x=-g
$$

donde:

$$
\lambda\geq0
$$

Un valor grande de \(\lambda\) produce un comportamiento más prudente, similar al descenso por gradiente.

Un valor pequeño se aproxima más a Gauss-Newton.

Este método puede mejorar la estabilidad cuando:

- la inicialización es imperfecta;
- la Hessiana aproximada está mal condicionada;
- el modelo es muy no lineal.

---

### 5.3.40. Importancia de la estimación inicial

En una función cuadrática convexa, la inicialización no cambia el mínimo final.

En un problema no lineal puede ser decisiva.

Una estimación inicial mala puede:

- converger a un mínimo local incorrecto;
- necesitar muchas iteraciones;
- producir pasos inestables;
- hacer fallar la linealización;
- dificultar el cierre de ciclos.

En Graph SLAM, la odometría suele proporcionar una trayectoria inicial.

---

### 5.3.41. Criterios de parada

Un optimizador iterativo necesita decidir cuándo detenerse.

Puede utilizar:

```text
coste suficientemente pequeño
cambio de coste muy pequeño
norma del gradiente pequeña
actualización Δx pequeña
número máximo de iteraciones
```

Ejemplos:

$$
\lVert\Delta x\rVert<\varepsilon_x
$$

o:

$$
|F_{k+1}-F_k|<\varepsilon_F
$$

Detenerse no garantiza necesariamente haber encontrado el mínimo global.

---

### 5.3.42. Outliers y pérdidas robustas

El coste cuadrático penaliza fuertemente los errores grandes.

Esto es útil con ruido gaussiano, pero peligroso ante una medición incorrecta.

Un falso cierre de ciclo puede producir un residuo enorme y dominar el coste total.

En esos casos se utilizan pérdidas robustas:

$$
F(x)=
\sum_k
\rho\left(
e_k^T\Omega_ke_k
\right)
$$

donde \(\rho\) crece más lentamente que el cuadrado para errores muy grandes.

Ejemplos habituales incluyen:

- Huber;
- Cauchy;
- Tukey.

---

### 5.3.43. Errores comunes

#### Confundir residuo y coste

El residuo puede ser vectorial. El coste es un escalar.

#### Sumar residuos con signo

Los errores positivos y negativos pueden cancelarse.

#### Ignorar la incertidumbre

Mediciones con precisiones diferentes no deberían influir igual.

#### Mezclar metros y radianes sin ponderación

La escala elegida puede dominar artificialmente la solución.

#### Creer que coste cero siempre es posible

Las mediciones ruidosas pueden ser incompatibles.

#### Creer que el menor residuo individual produce la mejor solución

La optimización minimiza el coste total.

#### Calcular explícitamente una inversa sin necesidad

En problemas numéricos suele ser preferible resolver sistemas lineales.

#### Suponer que todo mínimo es global

En problemas no lineales pueden existir mínimos locales.

#### Utilizar una inicialización arbitraria

La linealización puede ser válida solo cerca de una buena solución.

#### Ignorar outliers

Una sola medición incorrecta puede deformar toda la estimación.

---

### 5.3.44. Preguntas de comprobación

1. ¿Qué diferencia existe entre residuo y coste?
2. ¿Por qué no se suman directamente residuos con signo?
3. ¿Qué representa una función objetivo?
4. ¿Qué significa minimizar una función?
5. ¿Dónde se encuentra el mínimo de \(F(x)=(x-z)^2\)?
6. ¿Cómo se comprueba el mínimo mediante la derivada?
7. ¿Por qué la media minimiza la suma de cuadrados?
8. ¿Qué ocurre cuando las mediciones son incompatibles?
9. ¿Qué diferencia existe entre mínimo local y global?
10. ¿Qué ventaja tiene una función convexa?
11. ¿Qué representa un peso \(w_k\)?
12. ¿Cómo se obtiene un peso a partir de una varianza?
13. ¿Qué es una media ponderada?
14. ¿Qué representa \(e^T\Omega e\)?
15. ¿Cómo se construye el coste global de un grafo?
16. ¿Qué aporta cada arista de un pose graph?
17. ¿Qué indica el gradiente?
18. ¿Qué representa la Hessiana?
19. ¿Qué es un sistema sobredeterminado?
20. ¿Qué son las ecuaciones normales?
21. ¿Qué diferencia existe entre mínimos cuadrados lineales y no lineales?
22. ¿Para qué se linealiza un residuo?
23. ¿Qué papel desempeña el jacobiano?
24. ¿Qué idea utiliza Gauss-Newton?
25. ¿Qué añade Levenberg–Marquardt?
26. ¿Por qué importa la inicialización?
27. ¿Qué criterios pueden detener una optimización?
28. ¿Por qué un outlier es peligroso con coste cuadrático?
29. ¿Qué función cumplen las pérdidas robustas?
30. ¿Cómo se conecta este apartado con Graph SLAM?

---

### 5.3.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `03_funcion_coste_minimos_cuadrados.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/03_funcion_coste_minimos_cuadrados.py)

El ejemplo estudia una variable escalar $x$ observada mediante tres mediciones:

```text
z₁ = 2.0
z₂ = 4.0
z₃ = 7.0
```

A partir de estas mediciones se construyen dos funciones objetivo:

#### Coste no ponderado

$$
F(x)
=
\sum_{k=1}^3
(x-z_k)^2
$$

#### Coste ponderado

$$
F_w(x)
=
\sum_{k=1}^3
w_k(x-z_k)^2
$$

La demostración permite observar que:

```text
los residuos dependen de la estimación x

cada residuo genera un coste individual

los costes individuales se suman

el mínimo no ponderado coincide con la media

el mínimo ponderado coincide con la media ponderada
```

Los datos deterministas utilizados son:

```python
ESTIMACION_INICIAL = 8.2
DOMINIO_X = (0.5, 8.7)


```

Por tanto:

```text
mediciones          = [2.0, 4.0, 7.0]
pesos               = [9.0, 1.0, 4.0]
estimación inicial  = 8.2
dominio de la curva = [0.5, 8.7]
```

---

#### Validación de mediciones y pesos

```python
def validar_datos(mediciones, pesos=None):
    """Valida mediciones escalares y, opcionalmente, sus pesos."""

    mediciones = np.asarray(mediciones, dtype=float)

    if mediciones.ndim != 1 or mediciones.size == 0:
        raise ValueError("Debe existir al menos una medición escalar.")

    if not np.all(np.isfinite(mediciones)):
        raise ValueError("Todas las mediciones deben ser finitas.")

    if pesos is None:
        return mediciones

    pesos = np.asarray(pesos, dtype=float)

    if pesos.shape != mediciones.shape:
        raise ValueError("Debe existir un peso por cada medición.")

    if not np.all(np.isfinite(pesos)):
        raise ValueError("Todos los pesos deben ser finitos.")

    if np.any(pesos <= 0.0):
        raise ValueError("Todos los pesos deben ser estrictamente positivos.")

    if float(np.sum(pesos)) <= 0.0:
        raise ValueError("La suma de los pesos debe ser positiva.")

    return mediciones, pesos
```

Esta función comprueba que:

- exista al menos una medición;
- las mediciones formen un vector unidimensional;
- todos sus valores sean finitos;
- exista un peso por cada medición;
- todos los pesos sean finitos;
- todos los pesos sean estrictamente positivos;
- la suma de pesos sea positiva.

Estas comprobaciones evitan construir una función de coste con datos inválidos.

---

#### Cálculo de los residuos

Para cada medición se utiliza la convención:

$$
e_k(x)=x-z_k
$$

```python
def calcular_residuos(estimacion, mediciones):
    """Calcula e_k(x) = x - z_k para todas las mediciones."""

    mediciones = validar_datos(mediciones)
    estimacion = float(estimacion)

    if not np.isfinite(estimacion):
        raise ValueError("La estimación debe ser finita.")

    return estimacion - mediciones
```

En la estimación inicial:

```text
x = 8.2
```

los residuos son:

```text
e₁ = 8.2 - 2.0 = 6.2
e₂ = 8.2 - 4.0 = 4.2
e₃ = 8.2 - 7.0 = 1.2
```

Por tanto:

```text
e(x) = [6.2, 4.2, 1.2]
```

El signo indica a qué lado de cada medición se encuentra la estimación.

---

#### Costes individuales no ponderados

Cada residuo se eleva al cuadrado:

$$
F_k(x)=e_k(x)^2
$$

```python
def calcular_costes_individuales(residuos):
    """Calcula las contribuciones no ponderadas e_k²."""

    residuos = np.asarray(residuos, dtype=float)

    if residuos.ndim != 1 or residuos.size == 0:
        raise ValueError("Se esperaba un vector no vacío de residuos.")

    if not np.all(np.isfinite(residuos)):
        raise ValueError("Los residuos deben ser finitos.")

    return residuos**2
```

En la estimación inicial:

```text
e₁² = 38.44
e₂² = 17.64
e₃² =  1.44
```

Los residuos no pueden cancelarse entre sí porque todas las contribuciones son no negativas.

---

#### Coste total no ponderado

```python
def calcular_coste_total(estimacion, mediciones):
    """Calcula F(x) = sum_k (x - z_k)²."""

    residuos = calcular_residuos(estimacion, mediciones)
    return float(np.sum(calcular_costes_individuales(residuos)))
```

La función calcula:

$$
F(x)
=
e_1^2+e_2^2+e_3^2
$$

En $x=8.2$:

$$
F(8.2)
=
38.44+17.64+1.44
=
57.52
$$

Este único escalar permite comparar distintas estimaciones.

---

#### Costes individuales ponderados

En el problema ponderado, cada contribución se multiplica por un peso:

$$
F_k^w(x)
=
w_ke_k(x)^2
$$

```python
def calcular_costes_ponderados_individuales(estimacion, mediciones, pesos):
    """Calcula w_k (x - z_k)² para cada medición."""

    mediciones, pesos = validar_datos(mediciones, pesos)
    residuos = calcular_residuos(estimacion, mediciones)
    return pesos * residuos**2
```

Con los pesos:

```text
w = [9.0, 1.0, 4.0]
```

las contribuciones iniciales son:

```text
w₁e₁² = 9 · 38.44 = 345.96
w₂e₂² = 1 · 17.64 =  17.64
w₃e₃² = 4 ·  1.44 =   5.76
```

La primera medición influye mucho más que la segunda porque su peso es nueve veces mayor.

---

#### Coste total ponderado

```python
def calcular_coste_ponderado(estimacion, mediciones, pesos):
    """Calcula F_w(x) = sum_k w_k (x - z_k)²."""

    return float(
        np.sum(
            calcular_costes_ponderados_individuales(
                estimacion,
                mediciones,
                pesos,
            )
        )
    )
```

La expresión utilizada es:

$$
F_w(x)
=
\sum_k
w_k(x-z_k)^2
$$

Para la estimación inicial:

$$
F_w(8.2)
=
345.96+17.64+5.76
=
369.36
$$

El coste ponderado no debe compararse numéricamente con el coste no ponderado como si ambos tuvieran la misma escala. Cada uno representa un objetivo diferente.

---

#### Media aritmética

```python
def calcular_media(mediciones):
    """Devuelve el mínimo analítico del coste no ponderado."""

    mediciones = validar_datos(mediciones)
    return float(np.mean(mediciones))
```

El mínimo analítico del coste no ponderado es:

$$
x^*
=
\frac{z_1+z_2+z_3}{3}
$$

En este ejemplo:

$$
x^*
=
\frac{2+4+7}{3}
=
4.333333
$$

Este valor minimiza:

$$
F(x)=\sum_k(x-z_k)^2
$$

---

#### Media ponderada

```python
def calcular_media_ponderada(mediciones, pesos):
    """Devuelve el mínimo analítico del coste ponderado."""

    mediciones, pesos = validar_datos(mediciones, pesos)
    return float(np.dot(pesos, mediciones) / np.sum(pesos))
```

El mínimo del coste ponderado es:

$$
x_w^*
=
\frac{\sum_k w_k z_k}{\sum_k w_k}
$$

Sustituyendo los valores:

$$
x_w^*
=
\frac{9\cdot2+1\cdot4+4\cdot7}{9+1+4}
$$

$$
x_w^*
=
\frac{50}{14}
=
3.571429
$$

El mínimo ponderado queda más cerca de la medición $z_1=2$, porque esta posee el peso más alto.

---

#### Primera derivada

```python
def calcular_derivada_coste(estimacion, mediciones, pesos=None):
    """Calcula la primera derivada del coste en una estimación."""

    mediciones = validar_datos(mediciones)
    residuos = calcular_residuos(estimacion, mediciones)

    if pesos is None:
        return float(2.0 * np.sum(residuos))

    _, pesos = validar_datos(mediciones, pesos)
    return float(2.0 * np.dot(pesos, residuos))
```

Para el coste no ponderado:

$$
F'(x)
=
2\sum_k(x-z_k)
$$

Para el coste ponderado:

$$
F_w'(x)
=
2\sum_k w_k(x-z_k)
$$

En la estimación inicial:

```text
F'(8.2)   = 23.2
F'w(8.2)  = 129.6
```

Una derivada positiva indica que el coste disminuye al mover la estimación hacia valores menores.

En los mínimos:

```text
F'(4.333333)   ≈ 0
F'w(3.571429)  ≈ 0
```

---

#### Segunda derivada y curvatura

```python
def calcular_segunda_derivada(mediciones, pesos=None):
    """Calcula la curvatura constante de la función cuadrática."""

    mediciones = validar_datos(mediciones)

    if pesos is None:
        return float(2.0 * mediciones.size)

    _, pesos = validar_datos(mediciones, pesos)
    return float(2.0 * np.sum(pesos))
```

En el caso no ponderado:

$$
F''(x)=2m
$$

Como existen tres mediciones:

$$
F''(x)=6
$$

En el caso ponderado:

$$
F_w''(x)
=
2\sum_k w_k
$$

Por tanto:

$$
F_w''(x)
=
2(9+1+4)
=
28
$$

Las dos curvaturas son positivas, por lo que ambas funciones son estrictamente convexas y poseen un único mínimo global.

---

#### Evaluación completa de una estimación

```python
def evaluar_estimacion(estimacion, mediciones, pesos):
    """Reúne residuos, costes, derivadas y mínimos para un valor de x."""

    mediciones, pesos = validar_datos(mediciones, pesos)
    estimacion = float(estimacion)
    residuos = calcular_residuos(estimacion, mediciones)
    costes = calcular_costes_individuales(residuos)
    costes_ponderados = pesos * costes

    return {
        "estimate": estimacion,
        "measurements": mediciones.copy(),
        "weights": pesos.copy(),
        "residuals": residuos,
        "individual_costs": costes,
        "weighted_individual_costs": costes_ponderados,
        "unweighted_cost": float(np.sum(costes)),
        "weighted_cost": float(np.sum(costes_ponderados)),
        "unweighted_derivative": calcular_derivada_coste(
            estimacion,
            mediciones,
        ),
        "weighted_derivative": calcular_derivada_coste(
            estimacion,
            mediciones,
            pesos,
        ),
        "unweighted_second_derivative": calcular_segunda_derivada(
            mediciones,
        ),
        "weighted_second_derivative": calcular_segunda_derivada(
            mediciones,
            pesos,
        ),
        "unweighted_minimum": calcular_media(mediciones),
        "weighted_minimum": calcular_media_ponderada(mediciones, pesos),
    }
```

Esta función reúne en una sola estructura:

```text
estimación actual
mediciones
pesos
residuos
costes individuales
costes ponderados individuales
coste total no ponderado
coste total ponderado
primera derivada
segunda derivada
mínimo no ponderado
mínimo ponderado
```

Esto permite evaluar nuevamente todos los valores cada vez que cambia $x$.

Para la estimación inicial se obtiene:

| Magnitud | Valor |
|---|---:|
| $x$ | `8.200000` |
| Residuos | `[6.2, 4.2, 1.2]` |
| Costes individuales | `[38.44, 17.64, 1.44]` |
| Coste no ponderado | `57.520000` |
| Coste ponderado | `369.360000` |
| Derivada no ponderada | `23.200000` |
| Derivada ponderada | `129.600000` |

---

#### Creación del dominio de representación

```python
def crear_dominio_coste(limites=DOMINIO_X, numero_puntos=420):
    """Crea el dominio usado para representar las funciones de coste."""

    if len(limites) != 2:
        raise ValueError("Los límites deben contener mínimo y máximo.")

    minimo, maximo = map(float, limites)

    if not np.isfinite(minimo) or not np.isfinite(maximo):
        raise ValueError("Los límites del dominio deben ser finitos.")

    if minimo >= maximo:
        raise ValueError("El límite inferior debe ser menor que el superior.")

    if numero_puntos < 100:
        raise ValueError("Se requieren al menos cien puntos para la curva.")

    return np.linspace(minimo, maximo, int(numero_puntos), dtype=float)
```

El dominio contiene 420 valores uniformemente distribuidos entre:

```text
0.5 y 8.7
```

Se exige un mínimo de cien puntos para obtener curvas suficientemente suaves.

---

#### Evaluación de las curvas de coste

```python
def evaluar_curvas_coste(dominio, mediciones, pesos):
    """Evalúa costes individuales, total y ponderado sobre un dominio."""

    mediciones, pesos = validar_datos(mediciones, pesos)
    dominio = np.asarray(dominio, dtype=float)

    if dominio.ndim != 1 or dominio.size == 0:
        raise ValueError("El dominio debe ser un vector no vacío.")

    if not np.all(np.isfinite(dominio)):
        raise ValueError("El dominio debe contener valores finitos.")

    residuos = dominio[np.newaxis, :] - mediciones[:, np.newaxis]
    curvas_individuales = residuos**2
    curvas_ponderadas = pesos[:, np.newaxis] * curvas_individuales

    return {
        "domain": dominio.copy(),
        "individual_curves": curvas_individuales,
        "weighted_individual_curves": curvas_ponderadas,
        "unweighted_curve": np.sum(curvas_individuales, axis=0),
        "weighted_curve": np.sum(curvas_ponderadas, axis=0),
    }
```

La función evalúa simultáneamente:

```text
curva individual de cada medición
curva individual ponderada
curva total no ponderada
curva total ponderada
```

Para cada valor del dominio se construye una matriz de residuos:

$$
R_{k,j}
=
x_j-z_k
$$

Después:

$$
F_k(x_j)=R_{k,j}^2
$$

y:

$$
F_k^w(x_j)
=
w_kR_{k,j}^2
$$

La suma por filas produce las dos funciones objetivo completas.

---

#### Creación del grafo de factores

```python
def crear_grafo_funcion_coste(mediciones, pesos):
    """Crea un grafo bipartito con una variable y un factor por medición."""

    mediciones, pesos = validar_datos(mediciones, pesos)
    graph = nx.Graph()
    graph.graph["name"] = "Función de coste y mínimos cuadrados"
    graph.graph["objective"] = "sum_k w_k * (x - z_k)^2"
    graph.graph["variable"] = "x"

    graph.add_node(
        "x",
        node_type="variable",
        bipartite=0,
        estimate=float(ESTIMACION_INICIAL),
        label="x",
        description="Variable escalar que se desea estimar.",
    )

    for index, (measurement, weight) in enumerate(
        zip(mediciones, pesos),
        start=1,
    ):
        factor = f"f{index}"
        graph.add_node(
            factor,
            node_type="measurement_factor",
            bipartite=1,
            measurement=float(measurement),
            weight=float(weight),
            sigma=float(1.0 / np.sqrt(weight)),
            label=factor,
        )
        graph.add_edge(
            "x",
            factor,
            relation="scalar_residual",
            measurement=float(measurement),
            weight=float(weight),
            residual_model="x - z_k",
            cost_model="w_k * residual^2",
        )

    return graph
```

El ejemplo utiliza un grafo bipartito:

```text
        f1(z₁,w₁)
       /
      x — f2(z₂,w₂)
       \
        f3(z₃,w₃)
```

El nodo `x` representa la variable escalar que se desea estimar.

Cada nodo `fk` representa un factor de medición.

El nodo variable almacena:

```text
node_type  = variable
estimate   = 8.2
label      = x
```

Cada factor almacena:

```text
measurement = z_k
weight      = w_k
sigma       = 1 / sqrt(w_k)
```

Cada arista entre `x` y un factor contiene:

```text
relation       = scalar_residual
measurement    = z_k
weight         = w_k
residual_model = x - z_k
cost_model     = w_k · residual²
```

La estructura del grafo muestra que cada medición aporta un término local a la función objetivo global.

---

#### Descenso por gradiente

```python
def realizar_descenso_gradiente(
    estimacion_inicial,
    mediciones,
    *,
    pesos=None,
    tasa_aprendizaje,
    iteraciones,
):
    """Ejecuta descenso por gradiente sobre el coste cuadrático elegido."""

    mediciones = validar_datos(mediciones)

    if pesos is not None:
        _, pesos = validar_datos(mediciones, pesos)

    tasa_aprendizaje = float(tasa_aprendizaje)

    if not np.isfinite(tasa_aprendizaje) or tasa_aprendizaje <= 0.0:
        raise ValueError("La tasa de aprendizaje debe ser positiva y finita.")

    if iteraciones < 1:
        raise ValueError("Se requiere al menos una iteración.")

    curvatura = calcular_segunda_derivada(mediciones, pesos)

    if tasa_aprendizaje >= 2.0 / curvatura:
        raise ValueError(
            "La tasa elegida no garantiza convergencia para esta cuadrática."
        )

    estimacion = float(estimacion_inicial)
    history = []

    for iteration in range(int(iteraciones) + 1):
        evaluation = evaluar_estimacion(estimacion, mediciones, PESOS)
        derivative = calcular_derivada_coste(
            estimacion,
            mediciones,
            pesos,
        )
        active_cost = (
            evaluation["unweighted_cost"]
            if pesos is None
            else evaluation["weighted_cost"]
        )

        history.append(
            {
                "iteration": iteration,
                "estimate": estimacion,
                "derivative": derivative,
                "active_cost": active_cost,
                "evaluation": evaluation,
            }
        )

        estimacion = estimacion - tasa_aprendizaje * derivative

    return history
```

La actualización utilizada es:

$$
x_{t+1}
=
x_t
-
\alpha F'(x_t)
$$

donde $\alpha$ es la tasa de aprendizaje.

Antes de ejecutar el descenso se comprueba:

```text
alpha > 0
```

y:

$$
\alpha
<
\frac{2}{F''(x)}
$$

Esta condición garantiza la convergencia para la función cuadrática utilizada.

En cada iteración se guardan:

```text
número de iteración
estimación
derivada
coste activo
evaluación completa
```

La demostración ejecuta dos procesos:

```text
descenso no ponderado
→ converge hacia la media aritmética

descenso ponderado
→ converge hacia la media ponderada
```

---

#### Resultados en el mínimo no ponderado

Para:

$$
x^*=4.333333
$$

se obtiene:

```text
residuos =
[ 2.333333, 0.333333, -2.666667 ]

costes individuales =
[ 5.444444, 0.111111, 7.111111 ]

coste mínimo no ponderado =
12.666667
```

El coste no llega a cero porque las tres mediciones son incompatibles entre sí.

No existe un único valor de $x$ que sea simultáneamente:

```text
2.0
4.0
7.0
```

---

#### Resultados en el mínimo ponderado

Para:

$$
x_w^*=3.571429
$$

se obtiene:

```text
residuos =
[ 1.571429, -0.428571, -3.428571 ]

costes ponderados individuales =
[22.224490, 0.183673, 47.020408]

coste mínimo ponderado =
69.428571
```

La tercera medición conserva una contribución elevada porque queda alejada del mínimo y posee un peso igual a cuatro.

---

#### Validación del grafo de factores

```python
def validar_grafo_funcion_coste(graph):
    """Valida la variable, los factores y los atributos de cada medición."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El ejemplo debe utilizar un nx.Graph no dirigido.")

    expected_nodes = {"x", "f1", "f2", "f3"}

    if set(graph.nodes()) != expected_nodes:
        raise ValueError("El grafo debe contener x y tres factores de medición.")

    if graph.nodes["x"].get("node_type") != "variable":
        raise ValueError("El nodo x debe representar una variable.")

    for index, (measurement, weight) in enumerate(
        zip(MEDICIONES, PESOS),
        start=1,
    ):
        factor = f"f{index}"

        if graph.nodes[factor].get("node_type") != "measurement_factor":
            raise ValueError(f"{factor} debe ser un factor de medición.")

        if not graph.has_edge("x", factor):
            raise ValueError(f"Falta la conexión entre x y {factor}.")

        edge = graph.edges["x", factor]

        if not np.isclose(edge.get("measurement"), measurement):
            raise ValueError(f"La medición almacenada en {factor} es incorrecta.")

        if not np.isclose(edge.get("weight"), weight):
            raise ValueError(f"El peso almacenado en {factor} es incorrecto.")

        if edge.get("residual_model") != "x - z_k":
            raise ValueError("El modelo de residuo debe ser x - z_k.")
```

La validación exige:

- un grafo no dirigido de NetworkX;
- exactamente un nodo variable llamado `x`;
- un factor por cada medición;
- una arista entre `x` y cada factor;
- correspondencia exacta entre medición y peso;
- una desviación estándar coherente con $1/\sqrt{w_k}$;
- los modelos de residuo y coste esperados.

---

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba mínimos, derivadas, curvas y descenso de coste."""

    validar_grafo_funcion_coste(graph)
    initial = result["initial"]
    unweighted_final = result["unweighted_final"]
    weighted_final = result["weighted_final"]
    curves = result["curves"]

    expected_mean = float(np.mean(MEDICIONES))
    expected_weighted_mean = float(np.dot(PESOS, MEDICIONES) / np.sum(PESOS))

    if not np.isclose(unweighted_final["estimate"], expected_mean):
        raise ValueError("El mínimo no ponderado debe coincidir con la media.")

    if not np.isclose(weighted_final["estimate"], expected_weighted_mean):
        raise ValueError(
            "El mínimo ponderado debe coincidir con la media ponderada."
        )

    if abs(unweighted_final["unweighted_derivative"]) > 1e-10:
        raise ValueError("La derivada no ponderada debe anularse en el mínimo.")

    if abs(weighted_final["weighted_derivative"]) > 1e-10:
        raise ValueError("La derivada ponderada debe anularse en el mínimo.")

    if unweighted_final["unweighted_second_derivative"] <= 0.0:
        raise ValueError("La segunda derivada no ponderada debe ser positiva.")

    if weighted_final["weighted_second_derivative"] <= 0.0:
        raise ValueError("La segunda derivada ponderada debe ser positiva.")

    if initial["unweighted_cost"] <= unweighted_final["unweighted_cost"]:
        raise ValueError("El descenso no ponderado debe reducir el coste.")

    if unweighted_final["weighted_cost"] <= weighted_final["weighted_cost"]:
        raise ValueError("La ponderación debe desplazar el mínimo del coste.")

    for history_key in ("unweighted_descent", "weighted_descent"):
        costs = [item["active_cost"] for item in result[history_key]]

        if any(next_cost >= cost for cost, next_cost in zip(costs, costs[1:])):
            raise ValueError(
                f"El coste de {history_key} debe disminuir estrictamente."
            )

    if np.any(curves["unweighted_curve"] < -1e-12):
        raise ValueError("La curva no ponderada no puede ser negativa.")

    if np.any(curves["weighted_curve"] < -1e-12):
        raise ValueError("La curva ponderada no puede ser negativa.")

    domain = curves["domain"]
    numerical_unweighted = float(domain[np.argmin(curves["unweighted_curve"])])
    numerical_weighted = float(domain[np.argmin(curves["weighted_curve"])])
    tolerance = float(domain[1] - domain[0]) * 1.1

    if abs(numerical_unweighted - expected_mean) > tolerance:
        raise ValueError("El mínimo numérico no ponderado no coincide con el analítico.")

    if abs(numerical_weighted - expected_weighted_mean) > tolerance:
        raise ValueError("El mínimo numérico ponderado no coincide con el analítico.")

    if len(result["states"]) < 50:
        raise ValueError("La animación debe contener al menos cincuenta estados.")

    graph.nodes["x"]["initial_estimate"] = float(ESTIMACION_INICIAL)
    graph.nodes["x"]["unweighted_estimate"] = expected_mean
    graph.nodes["x"]["weighted_estimate"] = expected_weighted_mean
    graph.nodes["x"]["estimate"] = expected_weighted_mean

    for index, factor in enumerate(("f1", "f2", "f3")):
        edge = graph.edges["x", factor]
        edge["initial_residual"] = float(initial["residuals"][index])
        edge["final_residual"] = float(weighted_final["residuals"][index])
        edge["initial_cost"] = float(
            initial["weighted_individual_costs"][index]
        )
        edge["final_cost"] = float(
            weighted_final["weighted_individual_costs"][index]
        )
```

La comprobación final verifica que:

- el mínimo no ponderado coincida con la media;
- el mínimo ponderado coincida con la media ponderada;
- las derivadas sean aproximadamente cero en sus mínimos;
- las segundas derivadas sean positivas;
- el coste sea siempre no negativo;
- los mínimos numéricos de las curvas coincidan con los analíticos;
- el descenso reduzca el coste;
- la secuencia no ponderada termine cerca de la media;
- la secuencia ponderada termine cerca de la media ponderada;
- los pesos desplacen realmente el mínimo;
- existan al menos cincuenta estados didácticos.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Variable escalar | 1 |
| Factores de medición | 3 |
| Nodos del grafo | 4 |
| Aristas del grafo | 3 |
| Estados de la demostración | 56 |
| Estimación inicial | `8.200000` |
| Media aritmética | `4.333333` |
| Media ponderada | `3.571429` |
| Coste inicial no ponderado | `57.520000` |
| Coste mínimo no ponderado | `12.666667` |
| Coste inicial ponderado | `369.360000` |
| Coste mínimo ponderado | `69.428571` |
| Curvatura no ponderada | `6.000000` |
| Curvatura ponderada | `28.000000` |

La idea central del código es:

```text
cada medición produce un residuo

cada residuo produce un coste local

la suma produce la función objetivo

el mínimo determina la mejor estimación
según el criterio elegido
```

---

### 5.3.46. Resultado visual

![Función de coste y mínimos cuadrados](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/03_funcion_coste_minimos_cuadrados.png)

La imagen resume la construcción y minimización de las funciones de coste.

La zona central contiene dos gráficas:

```text
coste no ponderado
coste ponderado
```

En ellas se muestran:

- las curvas individuales asociadas a cada medición;
- la suma total de las curvas;
- la estimación inicial;
- la secuencia de aproximación;
- el mínimo analítico;
- el coste alcanzado en el mínimo.

En la gráfica no ponderada, el mínimo se encuentra en la media:

```text
x* = 4.333333
```

En la gráfica ponderada, el mínimo se desplaza hacia las mediciones con mayor peso:

```text
x*w = 3.571429
```

El panel lateral presenta las mediciones, los pesos, los residuos y las contribuciones individuales al coste.

También aparece el grafo de factores:

```text
variable x
→ factores de medición
→ residuos locales
→ costes locales
→ suma global
```

La imagen permite observar que optimizar no significa modificar las mediciones ni mover la función objetivo. Lo que cambia es la estimación $x$, que se desplaza hasta una región de menor coste.

---

### 5.3.47. Vídeo o demostración visual

[03_funcion_coste_minimos_cuadrados.webm](https://github.com/user-attachments/assets/3c1bde5f-e11c-4a1e-952a-e28e7f24ad14)

El vídeo recoge la demostración completa desde la aparición de las mediciones hasta la conexión final con Pose Graph SLAM.

La animación comienza mostrando la variable escalar:

```
text
x = 8.2
```

y las mediciones:

```text
z₁ = 2.0
z₂ = 4.0
z₃ = 7.0
```

A continuación se calculan los residuos:

$$
e_k(x)=x-z_k
$$

Cada residuo se transforma en una parábola individual:

$$
F_k(x)=(x-z_k)^2
$$

Las tres parábolas se suman para construir:

$$
F(x)=\sum_k(x-z_k)^2
$$

Durante la primera parte del vídeo se muestran progresivamente:

1. la variable que se desea estimar;
2. las tres mediciones;
3. los residuos con respecto a la estimación inicial;
4. los costes individuales;
5. la suma de los costes;
6. la función objetivo no ponderada;
7. la estimación inicial sobre la curva;
8. la derivada en ese punto;
9. la dirección de descenso;
10. las sucesivas actualizaciones;
11. la reducción del coste;
12. la llegada al mínimo no ponderado;
13. la media como solución analítica.

La estimación se desplaza desde:

```text
x inicial = 8.200000
```

hacia:

```text
x* = 4.333333
```

El coste no ponderado disminuye desde:

```text
57.520000
```

hasta:

```text
12.666667
```

La segunda parte introduce los pesos:

```text
w = [9.0, 1.0, 4.0]
```

Se muestran entonces las contribuciones:

$$
w_k(x-z_k)^2
$$

y la función:

$$
F_w(x)
=
\sum_k w_k(x-z_k)^2
$$

El vídeo permite observar cómo el mínimo cambia desde la media aritmética hasta la media ponderada:

```text
media             = 4.333333
media ponderada   = 3.571429
```

Después se ejecuta una nueva secuencia de descenso hacia:

```text
x*w = 3.571429
```

El coste ponderado disminuye desde:

```text
369.360000
```

hasta:

```text
69.428571
```

La animación también muestra el grafo de factores, donde cada medición genera:

```text
un factor
un residuo
un coste local
```

El vídeo termina conectando el ejemplo escalar con Pose Graph SLAM:

$$
F(x)
=
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

En un pose graph, la variable escalar se sustituye por muchas poses y cada arista aporta un término ponderado a la función de coste global.

La idea final de la demostración es:

```text
mediciones
→ residuos
→ costes individuales
→ coste global
→ gradiente
→ actualización
→ mínimo
```
---

### 5.3.48. Resumen rápido

- Una función de coste asigna un valor escalar a una estimación.
- Un residuo y un coste no son lo mismo.
- El cuadrado evita la cancelación de signos.
- Los errores grandes reciben una penalización mayor.
- Una medición escalar produce \(F(x)=(x-z)^2\).
- El mínimo de esa parábola está en \(x=z\).
- Varias mediciones producen una suma de cuadrados.
- La media minimiza la suma de cuadrados no ponderada.
- La media ponderada minimiza la suma de cuadrados ponderada.
- Los pesos pueden proceder de la inversa de la varianza.
- En forma vectorial se utiliza \(e^T\Omega e\).
- Cada arista de un grafo aporta un coste local.
- El coste global es la suma de todos los costes locales.
- Un mínimo global es el mejor punto de todo el dominio.
- Un mínimo local solo es mejor que los puntos cercanos.
- Las funciones convexas no contienen mínimos locales falsos.
- Los problemas de poses suelen ser no lineales.
- El gradiente indica la dirección de mayor crecimiento.
- El descenso utiliza la dirección opuesta al gradiente.
- La Hessiana describe la curvatura.
- Los mínimos cuadrados lineales pueden escribirse como \(\lVert Ax-b\rVert^2\).
- Las ecuaciones normales son \(A^TAx=A^Tb\).
- En problemas no lineales se linealizan los residuos.
- Gauss-Newton resuelve correcciones iterativas.
- Levenberg–Marquardt añade amortiguamiento.
- La estimación inicial puede determinar la convergencia.
- Los outliers pueden dominar un coste cuadrático.
- Las pérdidas robustas reducen su influencia.
- Graph SLAM minimiza una suma de errores ponderados.

---

### 5.3.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce las aristas como restricciones matemáticas |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos que se transforman en términos de coste |
| Mínimos cuadrados ponderados | Introduce pesos, covarianzas y matrices de información |
| Optimización no lineal | Resuelve funciones de coste cuyos residuos dependen de forma no lineal de las variables |
| Gauss-Newton | Linealiza los residuos y calcula una corrección |
| Levenberg–Marquardt | Amortigua la actualización para mejorar la estabilidad |
| Pérdidas robustas | Reducen la influencia de mediciones atípicas |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Construye el coste global a partir de odometrías, observaciones y cierres de ciclo |
| Pose Graph SLAM | Cada arista aporta \(e_{ij}^T\Omega_{ij}e_{ij}\) |
| Fusión sensorial | Combina mediciones con distintas incertidumbres |
| Calibración | Ajusta parámetros minimizando diferencias entre observaciones y predicciones |

---

### 5.3.50. Siguiente lectura recomendada

Después de comprender cómo se construye una función de coste, la continuidad natural es:

```text
residuos
→ costes locales
→ coste global
→ derivadas
→ sistema lineal
→ actualización de variables
→ nueva evaluación
```

Las siguientes lecturas recomendadas son:

1. **Mínimos cuadrados ponderados**  
   Para estudiar cómo la incertidumbre modifica la influencia de cada medición.

2. **Optimización no lineal**  
   Para comprender por qué las poses requieren iteraciones y linealizaciones.

3. **Gauss-Newton y Levenberg–Marquardt**  
   Para calcular las actualizaciones que reducen el coste.

4. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para aplicar la función de coste a una trayectoria completa.

> **Idea de continuidad:**  
> En este apartado se ha definido qué significa que una solución tenga un coste menor. El siguiente paso es calcular de forma eficiente qué modificación de las variables reduce ese coste.

---

<a id="5-4-incertidumbre-covarianza-y-matriz-de-informacion"></a>

## 5.4. Incertidumbre, covarianza y matriz de información

En los apartados anteriores se ha visto que una medición produce un residuo y que ese residuo contribuye a una función de coste.

Sin embargo, no todas las mediciones son igual de fiables.

```text
Una medición puede ser muy precisa.

Otra puede tener una dispersión mucho mayor.

Ambas pueden producir el mismo residuo geométrico,
pero no deberían influir con la misma intensidad.
```

La incertidumbre permite representar matemáticamente cuánto confiamos en una medición.

En el caso escalar puede utilizarse una varianza:

$$
\sigma^2
$$

En el caso vectorial se utiliza una matriz de covarianza:

$$
\Sigma
$$

La matriz de información es su inversa:

$$
\Omega=\Sigma^{-1}
$$

Conceptualmente:

```text
incertidumbre pequeña
→ covarianza pequeña
→ información grande
→ peso alto en la optimización

incertidumbre grande
→ covarianza grande
→ información pequeña
→ peso bajo en la optimización
```

En Graph SLAM, cada arista puede almacenar:

```text
medición
covarianza
matriz de información
```

y su coste ponderado se expresa como:

$$
F_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

```mermaid
flowchart LR
    A["Sensor"]
    B["Medición z"]
    C["Incertidumbre Σ"]
    D["Información Ω = Σ⁻¹"]
    E["Residuo e"]
    F["Coste eᵀΩe"]
    G["Peso en la optimización"]

    A --> B
    A --> C
    C --> D
    B --> E
    D --> F
    E --> F
    F --> G

    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam"
```

---

### 5.4.1. Idea central

La incertidumbre no indica cuánto error contiene exactamente una medición concreta.

Indica la dispersión esperada del proceso de medición.

Por ejemplo:

```text
Medición A:
posición = 3.0 m
desviación estándar = 0.05 m

Medición B:
posición = 3.0 m
desviación estándar = 0.80 m
```

Las dos mediciones tienen el mismo valor central, pero no expresan la misma confianza.

La primera está mucho más concentrada alrededor de `3.0 m`.

La segunda admite una región mucho más amplia de valores plausibles.

---

### 5.4.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir error, ruido e incertidumbre;
2. interpretar una variable aleatoria;
3. definir media, varianza y desviación estándar;
4. interpretar una distribución gaussiana;
5. construir una covarianza escalar;
6. construir una matriz de covarianza;
7. interpretar los elementos de la diagonal;
8. interpretar los términos de correlación;
9. reconocer una matriz simétrica;
10. reconocer una matriz definida positiva;
11. distinguir incertidumbre isotrópica y anisotrópica;
12. interpretar círculos y elipses de incertidumbre;
13. relacionar autovalores y ejes de una elipse;
14. relacionar autovectores y orientación de una elipse;
15. calcular una matriz de información;
16. interpretar la información como confianza;
17. relacionar peso y varianza;
18. calcular un coste de Mahalanobis;
19. comparar dos mediciones con distinta incertidumbre;
20. comprender la fusión de mediciones;
21. calcular una media ponderada;
22. distinguir ruido independiente y correlacionado;
23. interpretar incertidumbre en posición y orientación;
24. reconocer problemas de unidades;
25. transformar covarianzas entre sistemas de referencia;
26. comprender la propagación de incertidumbre;
27. reconocer la aproximación lineal mediante jacobianos;
28. interpretar incertidumbre de odometría;
29. interpretar incertidumbre de LiDAR;
30. interpretar incertidumbre de cámara;
31. interpretar incertidumbre de IMU;
32. distinguir precisión y exactitud;
33. reconocer sensores sesgados;
34. reconocer covarianzas demasiado optimistas;
35. reconocer covarianzas demasiado conservadoras;
36. entender el efecto de la información en Graph SLAM;
37. interpretar el peso de un cierre de ciclo;
38. reconocer matrices mal condicionadas;
39. comprender por qué no debe invertirse una covarianza singular;
40. conectar incertidumbre, coste y optimización.

---

### 5.4.3. Medición determinista y medición incierta

Una medición determinista se escribiría simplemente como:

$$
z=3.0
$$

Una medición incierta necesita además una descripción de su dispersión:

$$
z\sim\mathcal{N}(\mu,\sigma^2)
$$

donde:

- \(\mu\) es el valor medio;
- \(\sigma^2\) es la varianza;
- \(\sigma\) es la desviación estándar.

Por ejemplo:

$$
z\sim\mathcal{N}(3.0,0.05^2)
$$

indica una medición muy concentrada alrededor de `3.0`.

---

### 5.4.4. Variable aleatoria

Una variable aleatoria representa una magnitud cuyo valor no se conoce de forma exacta antes de observarla.

Puede representar:

- ruido de un encoder;
- error de profundidad;
- error angular de una IMU;
- error de correspondencia;
- posición estimada de un landmark;
- transformación entre sensores.

No significa que la magnitud física cambie arbitrariamente.

Significa que nuestro conocimiento sobre ella se modela probabilísticamente.

---

### 5.4.5. Media

La media representa el centro esperado de una distribución.

Para una variable aleatoria \(X\):

$$
\mu=E[X]
$$

En un conjunto de observaciones:

$$
x_1,x_2,\ldots,x_n
$$

la media muestral es:

$$
\bar x=
\frac{1}{n}
\sum_{k=1}^{n}x_k
$$

La media no describe por sí sola la dispersión.

Dos sensores pueden tener la misma media y comportamientos muy diferentes.

---

### 5.4.6. Varianza

La varianza mide la dispersión cuadrática alrededor de la media:

$$
\sigma^2
=
E[(X-\mu)^2]
$$

Una varianza pequeña indica que los valores suelen estar cerca de la media.

Una varianza grande indica una distribución más extendida.

La varianza tiene unidades al cuadrado:

```text
posición en metros
→ varianza en metros²

ángulo en radianes
→ varianza en radianes²
```

---

### 5.4.7. Desviación estándar

La desviación estándar es:

$$
\sigma=\sqrt{\sigma^2}
$$

Tiene las mismas unidades que la variable original.

Por ello suele ser más intuitiva que la varianza.

Ejemplo:

```text
σ = 0.10 m
```

indica una dispersión típica del orden de diez centímetros.

---

### 5.4.8. Distribución gaussiana

Una distribución gaussiana unidimensional se representa como:

$$
p(x)=
\frac{1}{\sqrt{2\pi\sigma^2}}
\exp\left(
-\frac{(x-\mu)^2}{2\sigma^2}
\right)
$$

Sus parámetros son:

```text
μ:
centro de la distribución

σ²:
dispersión
```

Al aumentar \(\sigma\):

- la curva se hace más ancha;
- su altura máxima disminuye;
- se consideran plausibles valores más alejados de la media.

---

### 5.4.9. Regla aproximada de una gaussiana

En una distribución gaussiana unidimensional:

```text
aproximadamente 68 %:
dentro de ±1σ

aproximadamente 95 %:
dentro de ±2σ

aproximadamente 99.7 %:
dentro de ±3σ
```

Esta regla ayuda a interpretar las regiones de confianza.

No significa que todos los errores reales sigan exactamente una distribución gaussiana.

---

### 5.4.10. Ruido

El ruido representa variaciones aleatorias en las mediciones.

Un modelo frecuente es:

$$
z=z^{\text{verdadero}}+\varepsilon
$$

con:

$$
\varepsilon\sim\mathcal{N}(0,\sigma^2)
$$

El supuesto de media cero indica que el ruido no desplaza sistemáticamente las mediciones hacia un lado.

Cuando existe un desplazamiento sistemático se habla de sesgo.

---

### 5.4.11. Sesgo

Un sensor puede ser preciso pero estar sesgado.

Ejemplo:

```text
valor real:
10.0 m

mediciones:
10.48, 10.52, 10.50, 10.49 m
```

La dispersión es pequeña, pero el centro está desplazado.

Por tanto:

```text
precisión alta
exactitud baja
```

Una covarianza pequeña no corrige automáticamente un sesgo.

Si el modelo no incluye ese sesgo, el optimizador puede confiar demasiado en una medición sistemáticamente incorrecta.

---

### 5.4.12. Precisión y exactitud

#### Precisión

Indica cuánto se agrupan las mediciones entre sí.

#### Exactitud

Indica cuánto se aproximan al valor verdadero.

Pueden darse cuatro situaciones:

| Precisión | Exactitud | Interpretación |
|---|---|---|
| Alta | Alta | Mediciones concentradas y correctas |
| Alta | Baja | Mediciones concentradas pero sesgadas |
| Baja | Alta en promedio | Mediciones dispersas alrededor del valor verdadero |
| Baja | Baja | Mediciones dispersas y desplazadas |

La covarianza describe principalmente dispersión, no exactitud absoluta.

---

### 5.4.13. Incertidumbre escalar

En una medición escalar basta una varianza:

$$
\Sigma=\sigma^2
$$

La información escalar es:

$$
\Omega=
\frac{1}{\sigma^2}
$$

Por ejemplo:

```text
σ = 0.10
σ² = 0.01
Ω = 100
```

Si:

```text
σ = 1.00
σ² = 1.00
Ω = 1
```

la primera medición tiene cien veces más información.

---

### 5.4.14. Dos mediciones con distinta incertidumbre

Consideremos:

```text
Medición fiable:
z₁ = 4.0
σ₁ = 0.2

Medición poco fiable:
z₂ = 7.0
σ₂ = 1.5
```

Sus pesos son:

$$
w_1=
\frac{1}{0.2^2}
=
25
$$

$$
w_2=
\frac{1}{1.5^2}
\approx
0.444
$$

La primera medición influye mucho más en una estimación ponderada.

---

### 5.4.15. Media ponderada por incertidumbre

Para mediciones escalares independientes:

$$
z_1,z_2,\ldots,z_m
$$

con varianzas:

$$
\sigma_1^2,\sigma_2^2,\ldots,\sigma_m^2
$$

se utilizan pesos:

$$
w_k=
\frac{1}{\sigma_k^2}
$$

La estimación fusionada es:

$$
x^*
=
\frac{
\sum_{k=1}^{m}w_kz_k
}{
\sum_{k=1}^{m}w_k
}
$$

La solución queda más cerca de las mediciones con menor incertidumbre.

---

### 5.4.16. Ejemplo de fusión escalar

Con:

```text
z₁ = 4.0
σ₁ = 0.2
w₁ = 25

z₂ = 7.0
σ₂ = 1.5
w₂ ≈ 0.444
```

la media no ponderada sería:

$$
\frac{4.0+7.0}{2}=5.5
$$

La media ponderada es:

$$
x^*
=
\frac{
25\cdot4.0+
0.444\cdot7.0
}{
25+0.444
}
$$

aproximadamente:

$$
x^*\approx4.052
$$

La solución queda muy cerca de `4.0`.

---

### 5.4.17. Incertidumbre vectorial

Cuando una medición tiene varias componentes se utiliza un vector:

$$
z=
\begin{bmatrix}
z_1\\
z_2\\
\vdots\\
z_n
\end{bmatrix}
$$

y una matriz de covarianza:

$$
\Sigma=
E[
(z-\mu)
(z-\mu)^T
]
$$

La matriz contiene:

- varianzas en la diagonal;
- covarianzas fuera de la diagonal.

---

### 5.4.18. Matriz de covarianza 2D

Para una posición 2D:

$$
p=
\begin{bmatrix}
x\\
y
\end{bmatrix}
$$

la covarianza es:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & \sigma_{xy}\\
\sigma_{xy} & \sigma_y^2
\end{bmatrix}
$$

Los elementos significan:

```text
σx²:
incertidumbre en x

σy²:
incertidumbre en y

σxy:
relación estadística entre los errores de x e y
```

---

### 5.4.19. Diagonal de la covarianza

La diagonal contiene las varianzas individuales:

$$
\operatorname{diag}(\Sigma)
=
\begin{bmatrix}
\sigma_x^2\\
\sigma_y^2
\end{bmatrix}
$$

Si:

$$
\Sigma=
\begin{bmatrix}
0.01 & 0\\
0 & 0.25
\end{bmatrix}
$$

entonces:

```text
σx = 0.1
σy = 0.5
```

La medición es mucho más precisa en \(x\) que en \(y\).

---

### 5.4.20. Covarianza entre componentes

El término:

$$
\sigma_{xy}
$$

indica cómo varían conjuntamente los errores de \(x\) e \(y\).

#### Covarianza positiva

Cuando el error en \(x\) aumenta, el de \(y\) tiende también a aumentar.

#### Covarianza negativa

Cuando uno aumenta, el otro tiende a disminuir.

#### Covarianza nula

No existe correlación lineal en el modelo.

Covarianza nula no implica necesariamente independencia estadística completa.

---

### 5.4.21. Simetría

Una matriz de covarianza debe ser simétrica:

$$
\Sigma=\Sigma^T
$$

Por tanto:

$$
\sigma_{xy}=\sigma_{yx}
$$

Si una matriz obtenida numéricamente no es exactamente simétrica debido a redondeos, puede utilizarse:

$$
\Sigma_{\text{sim}}
=
\frac{\Sigma+\Sigma^T}{2}
$$

Sin embargo, una asimetría importante suele indicar un error de cálculo o de implementación.

---

### 5.4.22. Definición positiva

Una covarianza válida debe ser semidefinida positiva:

$$
v^T\Sigma v\geq0
$$

para cualquier vector \(v\).

Si se desea invertirla de forma ordinaria, normalmente se exige que sea definida positiva:

$$
v^T\Sigma v>0
$$

para cualquier \(v\neq0\).

Esto garantiza autovalores positivos y una inversa bien definida.

---

### 5.4.23. Covarianza singular

Una covarianza singular tiene al menos un autovalor igual a cero.

Puede representar una dirección sin incertidumbre en el modelo.

Sin embargo:

$$
\Sigma^{-1}
$$

no existe como inversa ordinaria.

Esto puede aparecer por:

- variables duplicadas;
- restricciones exactas;
- dimensiones no observables;
- errores de construcción;
- redondeo extremo;
- pesos infinitos.

En la práctica pueden utilizarse:

- regularización;
- pseudoinversa;
- eliminación de dimensiones deterministas;
- reformulación del modelo.

---

### 5.4.24. Incertidumbre isotrópica

Una incertidumbre isotrópica tiene la misma varianza en todas las direcciones:

$$
\Sigma=
\sigma^2I
$$

En dos dimensiones:

$$
\Sigma=
\begin{bmatrix}
\sigma^2 & 0\\
0 & \sigma^2
\end{bmatrix}
$$

La región de igual probabilidad tiene forma circular.

No existe una dirección preferente.

---

### 5.4.25. Incertidumbre anisotrópica

Una incertidumbre anisotrópica tiene distinta dispersión según la dirección.

Ejemplo:

$$
\Sigma=
\begin{bmatrix}
0.04 & 0\\
0 & 0.64
\end{bmatrix}
$$

La desviación estándar es:

```text
σx = 0.2
σy = 0.8
```

La región de confianza tiene forma elíptica y es mucho más alargada en \(y\).

---

### 5.4.26. Elipse de incertidumbre

En dos dimensiones, una región de igual distancia de Mahalanobis cumple:

$$
(p-\mu)^T
\Sigma^{-1}
(p-\mu)
=
c^2
$$

Esta ecuación describe una elipse.

El parámetro \(c\) determina el nivel de la región:

```text
c = 1:
elipse de una desviación típica generalizada

c = 2:
región más amplia

c = 3:
región todavía más amplia
```

La probabilidad exacta contenida depende de la dimensión.

---

### 5.4.27. Autovalores y tamaño de la elipse

Si:

$$
\Sigma=
Q\Lambda Q^T
$$

con:

$$
\Lambda=
\begin{bmatrix}
\lambda_1 & 0\\
0 & \lambda_2
\end{bmatrix}
$$

los semiejes de una elipse de nivel \(c\) son:

$$
a=c\sqrt{\lambda_1}
$$

$$
b=c\sqrt{\lambda_2}
$$

Autovalores grandes producen ejes largos.

Autovalores pequeños producen ejes cortos.

---

### 5.4.28. Autovectores y orientación de la elipse

Las columnas de \(Q\) son los autovectores de \(\Sigma\).

Estos vectores indican las direcciones principales de incertidumbre.

En una figura:

```text
autovector principal
→ dirección del eje mayor

segundo autovector
→ dirección del eje menor
```

Si existen términos de covarianza no nulos, la elipse puede aparecer girada respecto a los ejes globales.

---

### 5.4.29. Coeficiente de correlación

La correlación normalizada entre dos componentes es:

$$
\rho_{xy}
=
\frac{\sigma_{xy}}
{\sigma_x\sigma_y}
$$

Su valor está entre:

$$
-1\leq\rho_{xy}\leq1
$$

Interpretación:

```text
ρ ≈ 1:
correlación positiva fuerte

ρ ≈ -1:
correlación negativa fuerte

ρ ≈ 0:
correlación lineal débil o nula
```

---

### 5.4.30. Matriz de información

La matriz de información se define como:

$$
\Omega=\Sigma^{-1}
$$

La covarianza describe dispersión.

La información describe confianza o rigidez de la restricción.

```text
Σ grande
→ Ω pequeña

Σ pequeña
→ Ω grande
```

En un coste:

$$
F=e^T\Omega e
$$

la matriz de información determina cuánto penaliza cada dirección del residuo.

---

### 5.4.31. Información escalar

En una dimensión:

$$
\Omega=
\frac{1}{\sigma^2}
$$

Ejemplo:

| \(\sigma\) | \(\sigma^2\) | \(\Omega\) |
|---:|---:|---:|
| 0.1 | 0.01 | 100 |
| 0.2 | 0.04 | 25 |
| 0.5 | 0.25 | 4 |
| 1.0 | 1.00 | 1 |
| 2.0 | 4.00 | 0.25 |

Duplicar la desviación estándar divide la información entre cuatro.

---

### 5.4.32. Información vectorial

Para una covarianza diagonal:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & 0\\
0 & \sigma_y^2
\end{bmatrix}
$$

la información es:

$$
\Omega=
\begin{bmatrix}
1/\sigma_x^2 & 0\\
0 & 1/\sigma_y^2
\end{bmatrix}
$$

Cada componente recibe un peso inversamente proporcional a su varianza.

---

### 5.4.33. Coste de Mahalanobis

Para un residuo vectorial:

$$
e=
\begin{bmatrix}
e_x\\
e_y
\end{bmatrix}
$$

el coste es:

$$
F=e^T\Omega e
$$

Si \(\Omega\) es diagonal:

$$
F=
\frac{e_x^2}{\sigma_x^2}
+
\frac{e_y^2}{\sigma_y^2}
$$

Cada error se mide en relación con la incertidumbre esperada de su componente.

---

### 5.4.34. Mismo residuo, distinto coste

Supongamos un residuo escalar:

$$
e=0.5
$$

#### Sensor preciso

$$
\sigma=0.1
$$

$$
F=
\frac{0.5^2}{0.1^2}
=
25
$$

#### Sensor incierto

$$
\sigma=1.0
$$

$$
F=
\frac{0.5^2}{1.0^2}
=
0.25
$$

El residuo geométrico es idéntico, pero su interpretación estadística es muy diferente.

---

### 5.4.35. Curvas de coste con distinta incertidumbre

Para una medición escalar \(z\):

$$
F(x)
=
\frac{(x-z)^2}{\sigma^2}
$$

Una desviación estándar pequeña produce una parábola estrecha y muy curvada.

Una desviación estándar grande produce una parábola más ancha y plana.

```text
sensor fiable
→ alejarse del centro cuesta mucho

sensor poco fiable
→ el coste crece lentamente
```

Esta comparación es especialmente útil para una animación.

---

### 5.4.36. Incertidumbre en una pose 2D

Una pose de \(SE(2)\) tiene:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

Una covarianza sencilla puede ser:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

En un modelo más completo pueden existir correlaciones entre:

- posición \(x\);
- posición \(y\);
- orientación \(\theta\).

---

### 5.4.37. Problema de las unidades

En una pose 2D aparecen:

```text
metros
metros
radianes
```

La covarianza contiene:

```text
metros²
metros²
radianes²
```

y términos cruzados como:

```text
metros · radianes
```

No debe compararse directamente el tamaño numérico de una varianza angular con una varianza traslacional sin considerar las unidades.

La matriz de información se encarga de ponderar cada componente dentro del modelo elegido.

---

### 5.4.38. Transformación de covarianzas

Al cambiar de sistema de referencia, la media y la covarianza deben transformarse.

Para una transformación lineal:

$$
y=Ax+b
$$

la covarianza cambia como:

$$
\Sigma_y
=
A\Sigma_xA^T
$$

El término \(b\) no afecta a la covarianza porque solo desplaza la media.

---

### 5.4.39. Propagación no lineal

Si:

$$
y=f(x)
$$

y \(f\) es no lineal, una aproximación de primer orden utiliza el jacobiano:

$$
J=
\frac{\partial f}{\partial x}
$$

Entonces:

$$
\Sigma_y
\approx
J\Sigma_xJ^T
$$

Esta operación aparece en:

- composición de poses;
- odometría;
- proyección de cámara;
- transformación de landmarks;
- filtros de Kalman;
- linealización de restricciones.

---

### 5.4.40. Acumulación de incertidumbre en odometría

La odometría integra desplazamientos sucesivos.

Cada incremento introduce incertidumbre.

Conceptualmente:

```text
pose 0
→ incremento 1 con ruido
→ pose 1 incierta
→ incremento 2 con ruido
→ pose 2 todavía más incierta
```

La incertidumbre suele crecer con la distancia recorrida.

También puede cambiar de orientación debido a la rotación del sistema local del robot.

---

### 5.4.41. Incertidumbre de distintos sensores

#### Encoders y odometría

Sufren:

- deslizamiento;
- resolución limitada;
- errores de radio de rueda;
- errores de separación entre ruedas.

#### LiDAR

Sufre:

- ruido de rango;
- geometría poco informativa;
- superficies reflectantes;
- correspondencias ambiguas.

#### Cámara

Sufre:

- ruido de píxel;
- profundidad poco observable;
- desenfoque;
- iluminación;
- asociación de características.

#### IMU

Sufre:

- ruido;
- sesgos;
- deriva;
- integración temporal;
- cambios de temperatura.

Cada sensor requiere un modelo de incertidumbre diferente.

---

### 5.4.42. Peso de una arista en SLAM

En un grafo de poses, una arista puede almacenar:

```text
zᵢⱼ:
medición relativa

Σᵢⱼ:
covarianza

Ωᵢⱼ:
información
```

Su coste es:

$$
F_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Una arista con información grande intenta mantener las poses muy cerca de su medición.

Una arista con información pequeña permite una mayor desviación.

---

### 5.4.43. Cierre de ciclo fiable y poco fiable

Supongamos dos cierres de ciclo con el mismo residuo.

#### Cierre fiable

- coincidencia geométrica clara;
- muchas correspondencias;
- baja covarianza;
- alta información.

#### Cierre poco fiable

- pocas características;
- entorno repetitivo;
- alta covarianza;
- baja información.

El segundo debería deformar menos el mapa.

Sin embargo, si es un falso positivo, incluso un peso moderado puede ser peligroso. Para estos casos se utilizan validación geométrica y pérdidas robustas.

---

### 5.4.44. Errores comunes

#### Confundir desviación estándar y varianza

$$
\sigma\neq\sigma^2
$$

#### Utilizar pesos negativos

Una información válida no debe asignar pesos negativos a direcciones observables.

#### Invertir una matriz singular

Una covarianza singular no tiene inversa ordinaria.

#### Ignorar las unidades

Metros y radianes no deben ponderarse arbitrariamente.

#### Suponer independencia sin comprobarla

Una covarianza diagonal descarta correlaciones.

#### Utilizar covarianzas demasiado pequeñas

El optimizador confía demasiado en la medición.

#### Utilizar covarianzas demasiado grandes

La restricción apenas influye.

#### Confundir precisión con exactitud

Una medición muy concentrada puede estar sesgada.

#### Dibujar una elipse sin descomposición espectral

Los ejes y la orientación deben proceder de autovalores y autovectores.

#### Transformar la media pero no la covarianza

Ambas deben expresarse en sistemas de referencia coherentes.

---

### 5.4.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `04_incertidumbre_pesos.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/04_incertidumbre_pesos.py)

El ejemplo compara dos mediciones bidimensionales con niveles de incertidumbre muy diferentes:

```text
medición fiable
→ covarianza pequeña
→ información grande
→ peso alto

medición poco fiable
→ covarianza grande
→ información pequeña
→ peso bajo
```

Cada medición se representa mediante una media:

$$
\mu_k=
\begin{bmatrix}
\mu_{x,k}\\
\mu_{y,k}
\end{bmatrix}
$$

y una matriz de covarianza:

$$
\Sigma_k=
\begin{bmatrix}
\sigma_{x,k}^2 &
\rho_k\sigma_{x,k}\sigma_{y,k}\\
\rho_k\sigma_{x,k}\sigma_{y,k} &
\sigma_{y,k}^2
\end{bmatrix}
$$

La matriz de información es:

$$
\Omega_k=\Sigma_k^{-1}
$$

El coste asociado a un residuo se calcula mediante:

$$
F_k=e_k^T\Omega_ke_k
$$

Los datos deterministas utilizados por el programa son:

```python
CORRELACION_FIABLE = 0.35

MEDICION_POCO_FIABLE = np.array([4.2, 3.0], dtype=float)
SIGMAS_POCO_FIABLE = np.array([0.85, 1.20], dtype=float)
CORRELACION_POCO_FIABLE = -0.25

RESIDUO_COMUN = np.array([0.45, -0.30], dtype=float)
NIVEL_ELIPSE = 2.0


```

Por tanto:

```text
medición fiable:
μ₁ = (3.000 m, 2.000 m)
σ₁ = (0.180 m, 0.300 m)
ρ₁ = 0.350

medición poco fiable:
μ₂ = (4.200 m, 3.000 m)
σ₂ = (0.850 m, 1.200 m)
ρ₂ = -0.250

residuo común:
e = (0.450 m, -0.300 m)

nivel de las elipses:
c = 2
```

---

#### Validación de vectores bidimensionales

```python
def validar_vector_2d(vector, nombre="vector"):
    """Valida un vector bidimensional y devuelve una copia float."""

    vector = np.asarray(vector, dtype=float)

    if vector.shape != (2,):
        raise ValueError(f"{nombre} debe contener exactamente dos componentes.")

    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    return vector.copy()
```

Esta función obliga a que una medición, una media o un residuo:

- tenga exactamente dos componentes;
- sea convertible a valores reales;
- no contenga infinitos ni valores `NaN`;
- se devuelva como una copia independiente.

De esta manera se evita modificar accidentalmente los datos originales.

---

#### Validación del coeficiente de correlación

```python
def validar_correlacion(correlacion):
    """Valida un coeficiente de correlación estrictamente interior a [-1, 1]."""

    correlacion = float(correlacion)

    if not np.isfinite(correlacion):
        raise ValueError("La correlación debe ser finita.")

    if not -1.0 < correlacion < 1.0:
        raise ValueError("La correlación debe pertenecer al intervalo (-1, 1).")

    return correlacion
```

El coeficiente debe pertenecer al intervalo abierto:

$$
-1<\rho<1
$$

Los valores extremos \(\rho=\pm1\) producirían una covarianza singular en este ejemplo.

---

#### Construcción de una covarianza correlacionada

```python
def crear_covarianza_correlacionada(sigmas, correlacion=0.0):
    """Construye una covarianza 2D a partir de sigmas y correlación."""

    sigmas = validar_vector_2d(sigmas, "sigmas")
    correlacion = validar_correlacion(correlacion)

    if np.any(sigmas <= 0.0):
        raise ValueError("Las desviaciones estándar deben ser positivas.")

    sigma_x, sigma_y = sigmas
    covarianza_xy = correlacion * sigma_x * sigma_y

    covarianza = np.array(
        [
            [sigma_x**2, covarianza_xy],
            [covarianza_xy, sigma_y**2],
        ],
        dtype=float,
    )

    validar_covarianza(covarianza)
    return covarianza
```

A partir de:

```text
σx
σy
ρ
```

se construye:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & \rho\sigma_x\sigma_y\\
\rho\sigma_x\sigma_y & \sigma_y^2
\end{bmatrix}
$$

Para la medición fiable:

$$
\Sigma_1=
\begin{bmatrix}
0.0324 & 0.0189\\
0.0189 & 0.0900
\end{bmatrix}
$$

Para la medición poco fiable:

$$
\Sigma_2=
\begin{bmatrix}
0.7225 & -0.2550\\
-0.2550 & 1.4400
\end{bmatrix}
$$

Los términos situados fuera de la diagonal producen el giro de las elipses.

---

#### Validación de la covarianza

```python
def validar_covarianza(covarianza):
    """Comprueba dimensiones, simetría y definición positiva."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (2, 2):
        raise ValueError("La covarianza debe ser una matriz 2x2.")

    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")

    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")

    autovalores = np.linalg.eigvalsh(covarianza)

    if np.any(autovalores <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return covarianza.copy()
```

La función comprueba:

- dimensiones \(2\times2\);
- valores finitos;
- simetría;
- autovalores estrictamente positivos.

La condición:

$$
\lambda_i>0
$$

garantiza que la matriz sea definida positiva y pueda invertirse.

---

#### Cálculo de la matriz de información

```python
def calcular_matriz_informacion(covarianza):
    """Calcula Ω = Σ⁻¹ después de validar la covarianza."""

    covarianza = validar_covarianza(covarianza)
    informacion = np.linalg.inv(covarianza)

    if not np.all(np.isfinite(informacion)):
        raise ValueError("La matriz de información contiene valores no finitos.")

    if not np.allclose(informacion, informacion.T, atol=1e-12):
        raise ValueError("La matriz de información debe ser simétrica.")

    return informacion
```

La información se calcula mediante:

$$
\Omega=\Sigma^{-1}
$$

Las matrices obtenidas son aproximadamente:

$$
\Omega_1=
\begin{bmatrix}
35.172875 & -7.386304\\
-7.386304 & 12.662235
\end{bmatrix}
$$

$$
\Omega_2=
\begin{bmatrix}
1.476355 & 0.261438\\
0.261438 & 0.740741
\end{bmatrix}
$$

La traza resume parcialmente la magnitud de la información:

```text
tr(Ω₁) = 47.835110
tr(Ω₂) =  2.217096
```

La medición fiable tiene una matriz de información mucho mayor.

---

#### Recuperación de las desviaciones estándar

```python
def calcular_desviaciones_estandar(covarianza):
    """Recupera las desviaciones estándar desde la diagonal de Σ."""

    covarianza = validar_covarianza(covarianza)
    return np.sqrt(np.diag(covarianza))
```

La diagonal de la covarianza contiene las varianzas:

$$
\operatorname{diag}(\Sigma)=
\begin{bmatrix}
\sigma_x^2\\
\sigma_y^2
\end{bmatrix}
$$

Por ello:

$$
\sigma=
\sqrt{\operatorname{diag}(\Sigma)}
$$

---

#### Recuperación de la correlación

```python
def calcular_correlacion(covarianza):
    """Calcula ρxy = σxy / (σx σy)."""

    covarianza = validar_covarianza(covarianza)
    sigmas = calcular_desviaciones_estandar(covarianza)
    return float(covarianza[0, 1] / (sigmas[0] * sigmas[1]))
```

La correlación se obtiene mediante:

$$
\rho=
\frac{\sigma_{xy}}
{\sigma_x\sigma_y}
$$

El programa recupera:

```text
ρ₁ =  0.350
ρ₂ = -0.250
```

Esto también sirve para comprobar que la covarianza se construyó correctamente.

---

#### Descomposición espectral de la covarianza

```python
def descomponer_covarianza(covarianza):
    """Devuelve autovalores y autovectores ordenados de mayor a menor."""

    covarianza = validar_covarianza(covarianza)
    autovalores, autovectores = np.linalg.eigh(covarianza)
    orden = np.argsort(autovalores)[::-1]

    return autovalores[orden], autovectores[:, orden]
```

La descomposición utilizada es:

$$
\Sigma=Q\Lambda Q^T
$$

donde:

- los autovalores de \(\Lambda\) determinan la dispersión en los ejes principales;
- los autovectores de \(Q\) determinan la orientación;
- los autovalores se ordenan de mayor a menor.

Para la medición fiable:

```text
λ₁ ≈ 0.095648
λ₂ ≈ 0.026752
```

Para la medición poco fiable:

```text
λ₁ ≈ 1.521394
λ₂ ≈ 0.641106
```

---

#### Parámetros de la elipse de incertidumbre

```python
def calcular_parametros_elipse(covarianza, nivel=NIVEL_ELIPSE):
    """Calcula anchura, altura, ángulo y área de una elipse de confianza."""

    nivel = float(nivel)

    if not np.isfinite(nivel) or nivel <= 0.0:
        raise ValueError("El nivel de la elipse debe ser positivo y finito.")

    autovalores, autovectores = descomponer_covarianza(covarianza)
    eje_mayor = nivel * np.sqrt(autovalores[0])
    eje_menor = nivel * np.sqrt(autovalores[1])
    vector_principal = autovectores[:, 0]
    angulo = np.degrees(np.arctan2(vector_principal[1], vector_principal[0]))

    return {
        "width": float(2.0 * eje_mayor),
        "height": float(2.0 * eje_menor),
        "angle_deg": float(angulo),
        "semi_major": float(eje_mayor),
        "semi_minor": float(eje_menor),
        "area": float(np.pi * eje_mayor * eje_menor),
        "eigenvalues": autovalores.copy(),
        "eigenvectors": autovectores.copy(),
    }
```

Para una elipse de nivel \(c\), sus semiejes son:

$$
a=c\sqrt{\lambda_1}
$$

$$
b=c\sqrt{\lambda_2}
$$

La anchura y la altura completas son:

$$
\text{anchura}=2a
$$

$$
\text{altura}=2b
$$

Su área es:

$$
A=\pi ab
$$

Con \(c=2\), los resultados son:

| Magnitud | Medición fiable | Medición poco fiable |
|---|---:|---:|
| Anchura | `1.237079 m` | `4.933792 m` |
| Altura | `0.654244 m` | `3.202764 m` |
| Ángulo | `73.362556°` | `107.702634°` |
| Área | `0.635663 m²` | `12.410683 m²` |

La elipse poco fiable ocupa un área casi veinte veces mayor.

---

#### Distancia euclídea

```python
def calcular_distancia_euclidea(residuo):
    """Calcula ||e||₂."""

    residuo = validar_vector_2d(residuo, "residuo")
    return float(np.linalg.norm(residuo))
```

Para el residuo común:

$$
e=
\begin{bmatrix}
0.45\\
-0.30
\end{bmatrix}
$$

la distancia euclídea es:

$$
\lVert e\rVert_2
=
\sqrt{0.45^2+(-0.30)^2}
=
0.540833
$$

Esta distancia es idéntica en las dos comparaciones porque se aplica exactamente el mismo vector.

---

#### Distancia de Mahalanobis cuadrada

```python
def calcular_distancia_mahalanobis_cuadrada(residuo, informacion):
    """Calcula d² = eᵀ Ω e."""

    residuo = validar_vector_2d(residuo, "residuo")
    informacion = np.asarray(informacion, dtype=float)

    if informacion.shape != (2, 2):
        raise ValueError("La información debe ser una matriz 2x2.")

    if not np.all(np.isfinite(informacion)):
        raise ValueError("La información debe contener valores finitos.")

    if not np.allclose(informacion, informacion.T, atol=1e-12):
        raise ValueError("La información debe ser simétrica.")

    coste = float(residuo.T @ informacion @ residuo)

    if coste < -1e-12:
        raise ValueError("La distancia de Mahalanobis no puede ser negativa.")

    return max(coste, 0.0)
```

La función calcula:

$$
d_M^2=e^T\Omega e
$$

También verifica:

- dimensiones \(2\times2\);
- valores finitos;
- simetría de la información;
- que el resultado no sea negativo salvo por un pequeño error numérico.

Para el mismo residuo:

```text
medición fiable:
eᵀΩ₁e = 10.256410

medición poco fiable:
eᵀΩ₂e = 0.295040
```

El residuo geométrico es el mismo, pero resulta mucho menos compatible con la medición precisa.

---

#### Distancia de Mahalanobis

```python
def calcular_distancia_mahalanobis(residuo, informacion):
    """Calcula la raíz de la distancia de Mahalanobis cuadrada."""

    return float(
        np.sqrt(
            calcular_distancia_mahalanobis_cuadrada(
                residuo,
                informacion,
            )
        )
    )
```

La distancia, sin elevar al cuadrado, es:

$$
d_M=\sqrt{e^T\Omega e}
$$

Los valores obtenidos son:

```text
dM fiable       = 3.202563
dM poco fiable  = 0.543176
```

---

#### Media no ponderada

```python
def calcular_media_no_ponderada(mediciones):
    """Calcula la media geométrica de varias mediciones 2D."""

    mediciones = np.asarray(mediciones, dtype=float)

    if mediciones.ndim != 2 or mediciones.shape[1] != 2:
        raise ValueError("Las mediciones deben formar una matriz n x 2.")

    if mediciones.shape[0] < 1 or not np.all(np.isfinite(mediciones)):
        raise ValueError("Debe existir al menos una medición 2D finita.")

    return np.mean(mediciones, axis=0)
```

Si se ignora la incertidumbre, la fusión es simplemente:

$$
\bar\mu=
\frac{\mu_1+\mu_2}{2}
$$

En el ejemplo:

$$
\bar\mu=
\begin{bmatrix}
3.600000\\
2.500000
\end{bmatrix}
$$

Este punto queda exactamente a mitad de camino entre las dos mediciones.

---

#### Fusión gaussiana mediante información

```python
def fusionar_mediciones_gaussianas(mediciones, covarianzas):
    """Fusiona gaussianas independientes mediante suma de informaciones."""

    mediciones = np.asarray(mediciones, dtype=float)

    if mediciones.ndim != 2 or mediciones.shape[1] != 2:
        raise ValueError("Las mediciones deben formar una matriz n x 2.")

    if len(covarianzas) != mediciones.shape[0]:
        raise ValueError("Debe existir una covarianza por medición.")

    informaciones = [
        calcular_matriz_informacion(covarianza)
        for covarianza in covarianzas
    ]

    informacion_fusionada = np.sum(informaciones, axis=0)
    covarianza_fusionada = np.linalg.inv(informacion_fusionada)

    termino = np.zeros(2, dtype=float)

    for medicion, informacion in zip(mediciones, informaciones):
        termino += informacion @ medicion

    media_fusionada = covarianza_fusionada @ termino

    return {
        "mean": media_fusionada,
        "covariance": covarianza_fusionada,
        "information": informacion_fusionada,
        "individual_information": informaciones,
    }
```

Para gaussianas independientes se suman las informaciones:

$$
\Omega_f=
\sum_k\Omega_k
$$

La covarianza fusionada es:

$$
\Sigma_f=\Omega_f^{-1}
$$

La media fusionada se calcula mediante:

$$
\mu_f=
\Sigma_f
\sum_k
\Omega_k\mu_k
$$

En este ejemplo:

$$
\mu_f=
\begin{bmatrix}
3.078925\\
2.120630
\end{bmatrix}
$$

La matriz de información fusionada es:

$$
\Omega_f=
\begin{bmatrix}
36.649230 & -7.124866\\
-7.124866 & 13.402976
\end{bmatrix}
$$

y la covarianza fusionada:

$$
\Sigma_f=
\begin{bmatrix}
0.030431 & 0.016177\\
0.016177 & 0.083210
\end{bmatrix}
$$

La solución queda claramente más cerca de la medición fiable.

Además, la incertidumbre fusionada es menor que la incertidumbre de cualquiera de las mediciones consideradas por separado bajo el supuesto de independencia.

---

#### Escalado de la incertidumbre

```python
def escalar_covarianza(covarianza, factor_sigma):
    """Escala las desviaciones estándar por un factor y Σ por su cuadrado."""

    covarianza = validar_covarianza(covarianza)
    factor_sigma = float(factor_sigma)

    if not np.isfinite(factor_sigma) or factor_sigma <= 0.0:
        raise ValueError("El factor de escala debe ser positivo y finito.")

    return covarianza * factor_sigma**2
```

Si las desviaciones estándar se multiplican por un factor \(s\):

$$
\sigma' = s\sigma
$$

la covarianza debe multiplicarse por:

$$
\Sigma'=s^2\Sigma
$$

La animación utiliza los factores:

```text
0.65
0.80
1.00
1.25
1.50
1.80
2.20
```

Al aumentar \(s\):

```text
crece el área de la elipse
disminuye la traza de la información
disminuye el coste del mismo residuo
```

Por ejemplo:

| Escala de \(\sigma\) | Área | `tr(Ω)` | \(e^T\Omega e\) |
|---:|---:|---:|---:|
| 0.65 | `5.243513` | `5.247564` | `0.698320` |
| 1.00 | `12.410683` | `2.217096` | `0.295040` |
| 1.50 | `27.924036` | `0.985376` | `0.131129` |
| 2.20 | `60.067705` | `0.458078` | `0.060959` |

---

#### Creación del grafo de factores

```python
def crear_grafo_incertidumbre(
    medicion_fiable,
    covarianza_fiable,
    medicion_poco_fiable,
    covarianza_poco_fiable,
):
    """Crea un grafo de factores con una variable y dos mediciones 2D."""

    medicion_fiable = validar_vector_2d(medicion_fiable, "medición fiable")
    medicion_poco_fiable = validar_vector_2d(
        medicion_poco_fiable,
        "medición poco fiable",
    )
    covarianza_fiable = validar_covarianza(covarianza_fiable)
    covarianza_poco_fiable = validar_covarianza(covarianza_poco_fiable)

    informacion_fiable = calcular_matriz_informacion(covarianza_fiable)
    informacion_poco_fiable = calcular_matriz_informacion(
        covarianza_poco_fiable
    )

    graph = nx.Graph()
    graph.graph["name"] = "Incertidumbre, covarianza e información"
    graph.graph["objective"] = "sum_k e_k.T @ Omega_k @ e_k"
    graph.graph["variable"] = "p"

    graph.add_node(
        "p",
        node_type="variable",
        dimension=2,
        label="p",
        description="Posición 2D que se desea estimar.",
    )

    factors = [
        (
            "f_fiable",
            "Medición fiable",
            medicion_fiable,
            covarianza_fiable,
            informacion_fiable,
            "Sensor A",
        ),
        (
            "f_poco_fiable",
            "Medición poco fiable",
            medicion_poco_fiable,
            covarianza_poco_fiable,
            informacion_poco_fiable,
            "Sensor B",
        ),
    ]

    for factor, label, measurement, covariance, information, sensor in factors:
        graph.add_node(
            factor,
            node_type="measurement_factor",
            bipartite=1,
            label=label,
            sensor=sensor,
            measurement=measurement.copy(),
            covariance=covariance.copy(),
            information=information.copy(),
            information_trace=float(np.trace(information)),
        )
        graph.add_edge(
            "p",
            factor,
            relation="gaussian_measurement_2d",
            measurement=measurement.copy(),
            covariance=covariance.copy(),
            information=information.copy(),
            residual_model="p - z_k",
            cost_model="e_k.T @ Omega_k @ e_k",
        )

    return graph
```

El programa crea un grafo no dirigido con tres nodos:

```text
p
f_fiable
f_poco_fiable
```

Su estructura conceptual es:

```text
f_fiable ── p ── f_poco_fiable
```

El nodo `p` representa la posición 2D que se desea estimar.

Cada factor almacena:

```text
medición
covarianza
información
traza de la información
sensor asociado
```

Cada arista guarda:

```text
relation       = gaussian_measurement_2d
measurement    = z_k
covariance     = Σ_k
information    = Ω_k
residual_model = p - z_k
cost_model     = e_kᵀ Ω_k e_k
```

Por tanto, cada factor aporta un término local:

$$
F_k(p)
=
(p-z_k)^T
\Omega_k
(p-z_k)
$$

y el objetivo total es:

$$
F(p)
=
\sum_k
(p-z_k)^T
\Omega_k
(p-z_k)
$$

---

#### Comparación completa de las mediciones

```python
def comparar_mediciones(
    medicion_fiable,
    covarianza_fiable,
    medicion_poco_fiable,
    covarianza_poco_fiable,
    residuo_comun,
):
    """Calcula el resumen numérico utilizado por la demostración."""

    mediciones = np.vstack(
        [
            validar_vector_2d(medicion_fiable, "medición fiable"),
            validar_vector_2d(
                medicion_poco_fiable,
                "medición poco fiable",
            ),
        ]
    )
    covarianzas = [
        validar_covarianza(covarianza_fiable),
        validar_covarianza(covarianza_poco_fiable),
    ]
    residuo_comun = validar_vector_2d(residuo_comun, "residuo común")
    informaciones = [
        calcular_matriz_informacion(covarianza)
        for covarianza in covarianzas
    ]
    elipses = [
        calcular_parametros_elipse(covarianza)
        for covarianza in covarianzas
    ]
    fusion = fusionar_mediciones_gaussianas(mediciones, covarianzas)

    return {
        "measurements": mediciones,
        "covariances": covarianzas,
        "informations": informaciones,
        "sigmas": [
            calcular_desviaciones_estandar(covarianza)
            for covarianza in covarianzas
        ],
        "correlations": [
            calcular_correlacion(covarianza)
            for covarianza in covarianzas
        ],
        "ellipses": elipses,
        "residual": residuo_comun,
        "euclidean_distance": calcular_distancia_euclidea(residuo_comun),
        "mahalanobis_squared": [
            calcular_distancia_mahalanobis_cuadrada(
                residuo_comun,
                informacion,
            )
            for informacion in informaciones
        ],
        "mahalanobis": [
            calcular_distancia_mahalanobis(
                residuo_comun,
                informacion,
            )
            for informacion in informaciones
        ],
        "unweighted_mean": calcular_media_no_ponderada(mediciones),
        "fusion": fusion,
        "fused_ellipse": calcular_parametros_elipse(
            fusion["covariance"],
        ),
    }
```

Esta función reúne todos los cálculos necesarios para la demostración:

1. agrupa las dos medias;
2. valida las covarianzas;
3. calcula las matrices de información;
4. obtiene desviaciones estándar;
5. recupera las correlaciones;
6. calcula las elipses;
7. evalúa el mismo residuo;
8. calcula las distancias de Mahalanobis;
9. calcula la media no ponderada;
10. realiza la fusión gaussiana;
11. calcula la elipse de la estimación fusionada.

El diccionario devuelto mantiene separados:

```text
measurements
covariances
informations
sigmas
correlations
ellipses
residual
euclidean_distance
mahalanobis_squared
mahalanobis
unweighted_mean
fusion
fused_ellipse
```

---

#### Validación del grafo

```python
def validar_grafo_incertidumbre(graph):
    """Valida la variable, los factores y sus matrices estadísticas."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El ejemplo debe utilizar un nx.Graph no dirigido.")

    expected_nodes = {"p", "f_fiable", "f_poco_fiable"}

    if set(graph.nodes()) != expected_nodes:
        raise ValueError("El grafo debe contener p y dos factores de medición.")

    if graph.nodes["p"].get("node_type") != "variable":
        raise ValueError("El nodo p debe representar una variable 2D.")

    for factor in ("f_fiable", "f_poco_fiable"):
        if graph.nodes[factor].get("node_type") != "measurement_factor":
            raise ValueError(f"{factor} debe representar un factor de medición.")

        if not graph.has_edge("p", factor):
            raise ValueError(f"Falta la arista entre p y {factor}.")

        edge = graph.edges["p", factor]
        covariance = validar_covarianza(edge["covariance"])
        information = np.asarray(edge["information"], dtype=float)

        if not np.allclose(
            covariance @ information,
            np.eye(2),
            atol=1e-10,
        ):
            raise ValueError("ΣΩ debe ser aproximadamente la identidad.")

        if edge.get("residual_model") != "p - z_k":
            raise ValueError("El modelo de residuo debe ser p - z_k.")

        if edge.get("cost_model") != "e_k.T @ Omega_k @ e_k":
            raise ValueError("El modelo de coste ponderado es incorrecto.")
```

La validación exige:

- un `nx.Graph` no dirigido;
- exactamente una variable y dos factores;
- una arista entre la variable y cada factor;
- matrices estadísticas válidas;
- que \(\Sigma\Omega\) sea aproximadamente la identidad;
- el modelo de residuo `p - z_k`;
- el coste de Mahalanobis `e_k.T @ Omega_k @ e_k`.

---

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba incertidumbres, costes, fusión y secuencia didáctica."""

    validar_grafo_incertidumbre(graph)
    comparison = result["comparison"]

    covariance_reliable, covariance_uncertain = comparison["covariances"]
    information_reliable, information_uncertain = comparison["informations"]
    ellipse_reliable, ellipse_uncertain = comparison["ellipses"]
    cost_reliable, cost_uncertain = comparison["mahalanobis_squared"]

    if np.linalg.det(covariance_reliable) >= np.linalg.det(covariance_uncertain):
        raise ValueError("La medición fiable debe tener menor covarianza.")

    if np.trace(information_reliable) <= np.trace(information_uncertain):
        raise ValueError("La medición fiable debe tener mayor información.")

    if ellipse_reliable["area"] >= ellipse_uncertain["area"]:
        raise ValueError("La elipse fiable debe tener menor área.")

    if cost_reliable <= cost_uncertain:
        raise ValueError(
            "El mismo residuo debe costar más en la medición fiable."
        )

    if not np.isclose(
        comparison["euclidean_distance"],
        np.linalg.norm(RESIDUO_COMUN),
    ):
        raise ValueError("La distancia euclídea del residuo es incorrecta.")

    unweighted = comparison["unweighted_mean"]
    weighted = comparison["fusion"]["mean"]

    distance_unweighted_to_reliable = np.linalg.norm(
        unweighted - MEDICION_FIABLE
    )
    distance_weighted_to_reliable = np.linalg.norm(
        weighted - MEDICION_FIABLE
    )

    if distance_weighted_to_reliable >= distance_unweighted_to_reliable:
        raise ValueError(
            "La fusión ponderada debe quedar más cerca de la medición fiable."
        )

    fused_covariance = comparison["fusion"]["covariance"]

    if np.linalg.det(fused_covariance) >= np.linalg.det(covariance_reliable):
        raise ValueError(
            "La fusión independiente debe reducir la incertidumbre resultante."
        )

    for covariance, information in zip(
        comparison["covariances"],
        comparison["informations"],
    ):
        if not np.allclose(covariance @ information, np.eye(2), atol=1e-10):
            raise ValueError("Una matriz de información no es la inversa de Σ.")

    scale_history = result["scale_history"]
    areas = [item["area"] for item in scale_history]
    traces = [item["information_trace"] for item in scale_history]
    costs = [item["cost"] for item in scale_history]

    if any(next_area <= area for area, next_area in zip(areas, areas[1:])):
        raise ValueError("El área debe crecer al aumentar la escala de sigma.")

    if any(next_trace >= trace for trace, next_trace in zip(traces, traces[1:])):
        raise ValueError("La información debe disminuir al crecer la covarianza.")

    if any(next_cost >= cost for cost, next_cost in zip(costs, costs[1:])):
        raise ValueError("El coste debe disminuir para el mismo residuo.")

    if len(result["states"]) < 50:
        raise ValueError("La animación debe contener al menos cincuenta estados.")

    graph.nodes["p"]["unweighted_estimate"] = unweighted.copy()
    graph.nodes["p"]["weighted_estimate"] = weighted.copy()
    graph.nodes["p"]["fused_covariance"] = fused_covariance.copy()
```

La comprobación final verifica que:

- la medición fiable tenga menor determinante de covarianza;
- su información tenga mayor traza;
- su elipse tenga menor área;
- el mismo residuo tenga un coste mayor en ella;
- la distancia euclídea sea correcta;
- la fusión ponderada quede más cerca de la medición fiable;
- la covarianza fusionada sea menor;
- todas las informaciones sean inversas de sus covarianzas;
- el área aumente al escalar la incertidumbre;
- la información disminuya;
- el coste del mismo residuo disminuya;
- existan al menos cincuenta estados didácticos.

Después de validar, el nodo `p` almacena:

```text
unweighted_estimate
weighted_estimate
fused_covariance
```

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Variables 2D | 1 |
| Factores de medición | 2 |
| Nodos del grafo | 3 |
| Aristas del grafo | 2 |
| Estados de la demostración | 59 |
| Área de la elipse fiable | `0.635663 m²` |
| Área de la elipse poco fiable | `12.410683 m²` |
| Distancia euclídea común | `0.540833 m` |
| Coste fiable | `10.256410` |
| Coste poco fiable | `0.295040` |
| Media no ponderada | `(3.600000, 2.500000)` |
| Fusión con información | `(3.078925, 2.120630)` |
| Área de la elipse fusionada | `0.598775 m²` |

La idea central del código es:

```text
la covarianza describe la dispersión

la información describe la confianza

el coste compara el residuo
con la incertidumbre esperada

la fusión favorece
las mediciones más informativas
```

---

### 5.4.46. Resultado visual

![Incertidumbre, covarianza y matriz de información](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/04_incertidumbre_pesos.png)

La imagen final compara de manera directa una medición fiable y otra poco fiable.

En el panel geométrico central aparecen:

- la medición fiable, situada en \((3.0,2.0)\);
- su elipse pequeña de incertidumbre;
- la medición poco fiable, situada en \((4.2,3.0)\);
- su elipse mucho más amplia;
- los ejes principales de ambas elipses;
- el mismo vector de residuo aplicado a las dos mediciones;
- la media sin pesos;
- la estimación fusionada utilizando las matrices de información;
- la elipse correspondiente a la fusión.

La medición fiable posee:

```text
Σ pequeña
Ω grande
elipse pequeña
peso alto
```

La medición poco fiable posee:

```text
Σ grande
Ω pequeña
elipse grande
peso bajo
```

Aunque el vector morado tiene la misma longitud euclídea en ambos casos, los costes mostrados son distintos:

```text
fiable:
eᵀΩ₁e = 10.2564

poco fiable:
eᵀΩ₂e = 0.2950
```

El panel inferior muestra el experimento de escalado:

```text
al aumentar la covarianza
→ crece la elipse
→ disminuye la información
→ disminuye el coste
```

En la parte derecha se muestran las matrices de covarianza e información y el grafo de factores:

```text
f₁ fiable ── p ── f₂ poco fiable
```

La figura termina conectando el ejemplo con SLAM:

```text
sensor
→ medición y covarianza
→ información
→ coste ponderado
→ optimización
```

---

### 5.4.47. Vídeo o demostración visual

[04_incertidumbre_pesos.webm](https://github.com/user-attachments/assets/7e42f49f-f384-43fc-926c-da1094ce8d00)

El vídeo recoge la demostración completa desde la aparición de la primera medición hasta su conexión con las aristas de SLAM.

La animación comienza mostrando que una medición no debe representarse únicamente mediante un punto.

Primero aparece la medición fiable:

```text
μ₁ = (3.0 m, 2.0 m)
σ₁ = (0.18 m, 0.30 m)
ρ₁ = 0.35
```

A continuación se construye su covarianza y se dibuja una elipse pequeña.

Después aparece la medición poco fiable:

```text
μ₂ = (4.2 m, 3.0 m)
σ₂ = (0.85 m, 1.20 m)
ρ₂ = -0.25
```

Su elipse es mucho mayor y presenta una orientación diferente debido a la correlación negativa.

La secuencia muestra progresivamente:

1. el valor central de una medición;
2. sus desviaciones estándar;
3. la matriz de covarianza;
4. la elipse asociada;
5. sus ejes principales;
6. la segunda medición;
7. la comparación entre las dos elipses;
8. la relación \(\Omega=\Sigma^{-1}\);
9. las dos matrices de información;
10. el mismo residuo aplicado a ambas mediciones;
11. la distancia euclídea común;
12. los dos costes de Mahalanobis;
13. el aumento progresivo de la covarianza;
14. el crecimiento del área de la elipse;
15. la disminución de la información;
16. la disminución del coste del mismo residuo;
17. la media no ponderada;
18. la fusión gaussiana;
19. el desplazamiento hacia la medición fiable;
20. la covarianza de la fusión;
21. el grafo de factores;
22. la conexión con odometría, LiDAR, cámara, IMU y SLAM.

Durante el experimento se mantiene fijo el residuo:

$$
e=
\begin{bmatrix}
0.45\\
-0.30
\end{bmatrix}
$$

Lo que cambia es la covarianza de la medición poco fiable.

El proceso observado es:

```text
aumenta σ
→ aumenta Σ
→ crece la elipse
→ disminuye Ω
→ disminuye eᵀΩe
```

Después se comparan dos estimaciones.

Sin utilizar incertidumbre:

```text
media sin pesos = (3.600000, 2.500000)
```

Utilizando información:

```text
fusión ponderada = (3.078925, 2.120630)
```

La segunda queda mucho más cerca de la medición fiable.

El vídeo termina mostrando el grafo:

```text
f₁ fiable ── p ── f₂ poco fiable
```

y la función objetivo:

$$
F(p)
=
\sum_k
(p-z_k)^T
\Omega_k
(p-z_k)
$$

La idea final de la animación es:

```text
cada arista aporta una medición

su covarianza describe la incertidumbre

su información determina el peso

el optimizador utiliza ambos datos
para construir el coste
```

---

### 5.4.48. Resumen rápido

- Una medición puede tener distintos niveles de incertidumbre.
- La incertidumbre describe dispersión esperada.
- La media describe el centro de una distribución.
- La varianza es la dispersión cuadrática.
- La desviación estándar tiene las unidades originales.
- Una gaussiana se caracteriza por media y covarianza.
- La covarianza escalar es \(\sigma^2\).
- Una matriz de covarianza contiene varianzas y correlaciones.
- La diagonal contiene las varianzas.
- Los términos fuera de la diagonal representan covarianzas.
- Una covarianza debe ser simétrica.
- Para invertirla debe ser definida positiva.
- Una covarianza singular no tiene inversa ordinaria.
- La incertidumbre isotrópica produce círculos.
- La incertidumbre anisotrópica produce elipses.
- Los autovalores determinan el tamaño de los ejes.
- Los autovectores determinan su orientación.
- La información es \(\Omega=\Sigma^{-1}\).
- Menor incertidumbre implica mayor información.
- Mayor información implica mayor peso.
- En una dimensión, \(w=1/\sigma^2\).
- El coste ponderado es \(e^T\Omega e\).
- Un mismo residuo puede producir costes diferentes.
- La media ponderada favorece mediciones fiables.
- Precisión y exactitud no son lo mismo.
- Un sensor preciso puede estar sesgado.
- La covarianza debe expresarse en el sistema de referencia correcto.
- La propagación lineal utiliza \(A\Sigma A^T\).
- La propagación no lineal aproximada utiliza \(J\Sigma J^T\).
- La odometría acumula incertidumbre.
- LiDAR, cámara e IMU necesitan modelos distintos.
- En SLAM, cada arista almacena una matriz de información.
- Un cierre de ciclo fiable debe tener mayor confianza.
- Una confianza excesiva puede deformar el mapa.
- Una confianza demasiado baja puede inutilizar una medición.
- Las pérdidas robustas complementan, pero no sustituyen, un buen modelo de incertidumbre.

---

### 5.4.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce covarianza e información como atributos de una arista |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define el residuo que será ponderado |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Explica cómo los pesos modifican el mínimo |
| Sensores | Cada sensor necesita un modelo de ruido e incertidumbre |
| Odometría | La incertidumbre crece al integrar desplazamientos |
| LiDAR | La geometría observada determina direcciones más o menos precisas |
| Cámara | La profundidad y la proyección generan incertidumbre anisotrópica |
| IMU | Los sesgos y la integración producen deriva |
| Fusión sensorial | Combina mediciones mediante sus covarianzas |
| Filtro de Kalman | Propaga y actualiza medias y covarianzas |
| Mínimos cuadrados ponderados | Utiliza la matriz de información como peso |
| Pérdidas robustas | Reducen la influencia de outliers no explicados por la covarianza |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Cada arista aporta \(e_{ij}^T\Omega_{ij}e_{ij}\) |
| Cierres de ciclo | Su confianza determina cuánto corrigen la trayectoria |
| Calibración | La incertidumbre permite comparar residuos de distintas fuentes |

---

### 5.4.50. Siguiente lectura recomendada

Después de comprender la covarianza y la información, la continuidad natural es:

```text
medición
→ incertidumbre
→ información
→ residuo ponderado
→ coste local
→ coste global
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **Mínimos cuadrados ponderados**  
   Para estudiar con más detalle cómo se combinan residuos y matrices de información.

2. **Propagación de incertidumbre**  
   Para transformar covarianzas mediante modelos lineales y no lineales.

3. **Optimización no lineal**  
   Para comprender cómo se actualizan las variables utilizando residuos ponderados.

4. **Gauss-Newton y Levenberg–Marquardt**  
   Para construir y resolver el sistema lineal aproximado.

5. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para aplicar covarianzas e información a odometrías y cierres de ciclo.

> **Idea de continuidad:**  
> No basta con conocer el error de una medición. También es necesario indicar cuánto debe confiar el optimizador en ese error. La matriz de información proporciona precisamente ese peso.

---

<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

En un grafo de restricciones relativas, las aristas indican cómo deben relacionarse unas variables con otras.

Por ejemplo, una medición entre dos poses puede expresar:

$$
z_{ij}\approx x_i^{-1}\oplus x_j
$$

Esta restricción permite conocer la posición de \(x_j\) respecto a \(x_i\), pero no determina por sí sola dónde está situado el conjunto completo respecto al mundo.

```text
las aristas relativas fijan la forma interna del grafo

pero no fijan su posición y orientación globales
```

Si todas las poses se trasladan y giran juntas, las transformaciones relativas pueden permanecer exactamente iguales.

El grafo conserva su geometría interna, pero puede “flotar” sobre el plano.

Para elegir un sistema de referencia se introduce un **prior**, es decir, una restricción absoluta sobre una variable.

```text
sin prior
→ existe libertad global de traslación y rotación

con prior
→ se define el origen y la orientación del mapa
```

En un problema de poses 2D, un prior sobre la primera pose puede escribirse como:

$$
x_0\approx z_0^{\text{prior}}
$$

Su coste es:

$$
F_0(x_0)
=
e_0(x_0)^T
\Omega_0
e_0(x_0)
$$

El coste total del grafo pasa a ser:

$$
F(x)
=
F_0(x_0)
+
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

```mermaid
flowchart LR
    W["Sistema de referencia mundial"]
    P["Prior sobre x₀"]
    X0["Pose x₀"]
    X1["Pose x₁"]
    X2["Pose x₂"]
    R1["Restricción relativa z₀₁"]
    R2["Restricción relativa z₁₂"]
    M["Mapa anclado"]

    W --> P
    P --> X0
    X0 --> R1
    R1 --> X1
    X1 --> R2
    R2 --> X2
    X2 --> M

    click R1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo"
    click M "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam"
```

---

### 5.5.1. Idea central

Un grafo formado exclusivamente por restricciones relativas puede determinar:

- distancias relativas;
- orientaciones relativas;
- forma de la trayectoria;
- coherencia interna;
- cierres de ciclo.

Sin embargo, no puede determinar de manera única:

- el origen global;
- la orientación global;
- la posición absoluta de la trayectoria.

La solución no es un único conjunto de poses, sino una familia de soluciones equivalentes.

---

### 5.5.2. Ejemplo intuitivo

Supongamos tres poses en línea:

```text
x₀ ── 1 m ── x₁ ── 1 m ── x₂
```

Una posible solución es:

```text
x₀ = (0, 0)
x₁ = (1, 0)
x₂ = (2, 0)
```

Otra solución igualmente válida es:

```text
x₀ = (10, 5)
x₁ = (11, 5)
x₂ = (12, 5)
```

Las diferencias relativas siguen siendo:

```text
x₁ - x₀ = 1 m
x₂ - x₁ = 1 m
```

El coste relativo no cambia.

---

### 5.5.3. Traslación global

Si todas las posiciones se trasladan mediante el mismo vector \(t\):

$$
p_i'=p_i+t
$$

entonces:

$$
p_j'-p_i'
=
(p_j+t)-(p_i+t)
$$

y:

$$
p_j'-p_i'=p_j-p_i
$$

Las restricciones relativas no pueden observar esa traslación común.

En dos dimensiones existen dos grados de libertad de traslación:

```text
traslación global en x
traslación global en y
```

---

### 5.5.4. Rotación global

En un grafo de poses 2D, también puede aplicarse una rotación global.

Si:

$$
x_i'=g\oplus x_i
$$

para una transformación global fija \(g\), entonces:

$$
(x_i')^{-1}\oplus x_j'
$$

mantiene la misma relación relativa que:

$$
x_i^{-1}\oplus x_j
$$

Por tanto, el grafo completo puede girarse sin cambiar sus mediciones relativas.

---

### 5.5.5. Libertad de gauge

La libertad global que no puede observarse recibe el nombre de **libertad de gauge**.

En un pose graph conectado de \(SE(2)\), normalmente existen tres grados de libertad de gauge:

```text
traslación global en x
traslación global en y
rotación global
```

En \(SE(3)\) aparecen seis:

```text
tres traslaciones
tres rotaciones
```

El término *gauge* indica que varias representaciones describen la misma geometría física relativa.

---

### 5.5.6. Soluciones equivalentes

Sea una solución:

$$
X=
\{x_0,x_1,\ldots,x_n\}
$$

Si se aplica la misma transformación global \(g\) a todas las poses:

$$
X'=
\{g\oplus x_0,g\oplus x_1,\ldots,g\oplus x_n\}
$$

entonces, para restricciones puramente relativas:

$$
F(X')=F(X)
$$

Ambos conjuntos pertenecen a la misma clase de equivalencia.

El optimizador no puede elegir uno de ellos sin información adicional.

---

### 5.5.7. El grafo puede conservar su forma

La ausencia de prior no significa que el grafo carezca de estructura.

Puede estar perfectamente determinada su geometría interna.

```text
distancias relativas:
determinadas

ángulos relativos:
determinados

posición global:
indeterminada

orientación global:
indeterminada
```

Esto distingue un problema de gauge de un problema con pocas restricciones internas.

---

### 5.5.8. Grafo flotante

Se dice que el grafo “flota” porque puede trasladarse o girarse como un bloque rígido.

La expresión es visualmente útil:

```text
las aristas mantienen unidos los nodos

pero nada une el conjunto al mundo
```

Una animación puede mostrar varias copias del mismo grafo en posiciones diferentes, todas con el mismo coste.

---

### 5.5.9. Qué es un prior

Un prior es una restricción que expresa conocimiento previo sobre una variable.

Para una pose:

$$
x_i\approx z_i^{\text{prior}}
$$

Puede representar:

- el origen elegido para el mapa;
- una pose conocida;
- una observación GPS;
- un landmark con posición conocida;
- una calibración previa;
- una condición inicial;
- una referencia externa.

En un factor graph, suele representarse mediante un factor unario.

---

### 5.5.10. Factor unario

Una restricción relativa conecta dos variables:

```text
xᵢ ── factor binario ── xⱼ
```

Un prior afecta a una sola:

```text
prior ── x₀
```

Por ello se denomina factor unario.

Su función de error depende únicamente de la variable anclada:

$$
e_0=e_0(x_0)
$$

---

### 5.5.11. Prior sobre una pose 2D

Para una pose:

$$
x_0=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

un prior puede fijar:

$$
z_0^{\text{prior}}
=
\begin{bmatrix}
p_x^0\\
p_y^0\\
\theta^0
\end{bmatrix}
$$

Un caso frecuente es:

$$
z_0^{\text{prior}}
=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

Así, la primera pose define el origen del mapa.

---

### 5.5.12. Residuo del prior

En forma simplificada:

$$
e_0=
x_0-z_0^{\text{prior}}
$$

En una implementación coherente con \(SE(2)\), puede utilizarse:

$$
e_0
=
\operatorname{Log}
\left(
(z_0^{\text{prior}})^{-1}
\oplus x_0
\right)
$$

La función `Log` transforma la diferencia de grupo en un vector del espacio tangente.

---

### 5.5.13. Coste del prior

El término de coste es:

$$
F_0
=
e_0^T
\Omega_0
e_0
$$

donde:

$$
\Omega_0=\Sigma_0^{-1}
$$

Una información grande obliga a que la pose quede muy cerca del valor prior.

Una información pequeña permite que el resto de las restricciones la desplace.

---

### 5.5.14. Prior duro

Un prior duro fija una variable exactamente.

Conceptualmente:

```text
x₀ no se optimiza
x₀ permanece constante
```

Puede implementarse:

- eliminando sus grados de libertad del sistema;
- marcando la variable como fija;
- imponiendo una restricción exacta.

Ventajas:

- elimina directamente el gauge;
- reduce el número de incógnitas;
- evita elegir una covarianza artificial.

---

### 5.5.15. Prior blando

Un prior blando permite modificar la variable, pero penaliza su separación respecto al valor conocido.

Se expresa mediante una covarianza finita:

$$
\Sigma_0
$$

y una información:

$$
\Omega_0=\Sigma_0^{-1}
$$

Ventajas:

- representa conocimiento absoluto incierto;
- permite fusionar GPS, balizas o landmarks conocidos;
- evita tratar como exacta una referencia ruidosa.

---

### 5.5.16. Diferencia entre fijar y medir

Debe distinguirse:

```text
pose fijada:
no forma parte de las variables libres

pose con prior:
sigue siendo una variable,
pero recibe un coste absoluto
```

Ambas estrategias eliminan el gauge si restringen suficientemente los grados de libertad globales.

No obstante, su interpretación probabilística y numérica es diferente.

---

### 5.5.17. Prior e inicialización no son lo mismo

Una estimación inicial es el punto desde el que comienza un método iterativo.

Un prior es una restricción que permanece en la función de coste.

```text
inicialización:
indica dónde empieza el optimizador

prior:
indica qué soluciones deben ser penalizadas
```

Asignar inicialmente:

```text
x₀ = (0,0,0)
```

no ancla el grafo si después \(x_0\) sigue siendo completamente libre y no existe un factor absoluto.

---

### 5.5.18. Origen del mapa

En muchos sistemas se elige:

$$
x_0=(0,0,0)
$$

Esto no significa necesariamente que el robot se encuentre en el origen de un sistema geográfico real.

Significa que:

```text
el mapa local adopta la primera pose
como origen y orientación de referencia
```

Todas las demás poses se interpretan respecto a ese marco.

---

### 5.5.19. Sistema local y sistema global

Un mapa puede ser coherente en un sistema local sin estar georreferenciado.

#### Sistema local

```text
origen elegido arbitrariamente
orientación definida por la primera pose
```

#### Sistema global

```text
coordenadas conocidas respecto al mundo
por ejemplo UTM, GPS o una instalación
```

Un prior local fija el gauge.

Un prior global también relaciona el mapa con una referencia física externa.

---

### 5.5.20. Landmark conocido

Un landmark con posición absoluta conocida puede anclar el grafo.

Supongamos:

$$
l_k=l_k^{\text{mundo}}
$$

Si el robot observa ese landmark mediante una restricción:

$$
z_{ik}\approx h(x_i,l_k)
$$

la posición conocida de \(l_k\) transmite información absoluta a la pose \(x_i\).

Después, las restricciones relativas propagan esa referencia al resto del grafo.

---

### 5.5.21. Un landmark puede no fijar toda la orientación

El efecto de un landmark depende del modelo de observación.

Por ejemplo, una única distancia a un punto conocido puede restringir la posición a una circunferencia, pero no determinar una pose completa.

Una observación de rumbo y distancia aporta más información.

Por tanto, para eliminar todo el gauge debe comprobarse qué grados de libertad observa realmente la restricción absoluta.

---

### 5.5.22. GPS como prior

Una medición GPS puede proporcionar una restricción absoluta sobre la posición:

$$
e_i^{\text{GPS}}
=
p_i-z_i^{\text{GPS}}
$$

Normalmente no fija directamente la orientación.

En \(SE(2)\), si solo se añade una posición GPS aislada, puede quedar libertad de rotación global alrededor de ese punto.

Varias observaciones GPS en poses diferentes pueden contribuir a determinar también la orientación de la trayectoria.

---

### 5.5.23. Brújula o rumbo absoluto

Una brújula puede proporcionar un prior angular:

$$
e_i^\theta
=
\operatorname{wrap}
(\theta_i-z_i^\theta)
$$

Este factor restringe la orientación global, pero no la traslación.

La combinación:

```text
posición absoluta
+
rumbo absoluto
```

puede anclar completamente una pose 2D.

---

### 5.5.24. Prior parcial

Un prior no tiene por qué restringir todas las componentes.

Puede afectar solo a:

- \(x\);
- \(y\);
- \(\theta\);
- una combinación de ellas.

Una matriz de información diagonal puede reflejarlo:

$$
\Omega_0=
\begin{bmatrix}
\omega_x & 0 & 0\\
0 & \omega_y & 0\\
0 & 0 & \omega_\theta
\end{bmatrix}
$$

Un peso nulo representa una dirección no restringida en el modelo idealizado.

---

### 5.5.25. Prior completo en \(SE(2)\)

Para eliminar los tres grados de libertad globales de un grafo 2D conectado, puede utilizarse un prior completo sobre una pose:

$$
\Omega_0\succ0
$$

Esto significa que la información es definida positiva y penaliza:

```text
traslación en x
traslación en y
orientación
```

La solución queda expresada en el marco definido por ese prior.

---

### 5.5.26. Componentes desconectadas

Si el grafo tiene varias componentes conectadas, un único prior solo ancla la componente que contiene la variable priorizada.

```text
componente A con prior:
anclada

componente B sin conexión:
continúa flotando
```

Cada componente independiente necesita suficiente información absoluta para eliminar su propio gauge.

---

### 5.5.27. Cierre de ciclo no sustituye al prior

Un cierre de ciclo mejora la consistencia interna:

```text
x₀ → x₁ → x₂ → x₃ → x₀
```

Puede corregir deriva y deformaciones relativas.

Sin embargo, todas las poses del ciclo todavía pueden trasladarse y girarse juntas.

Por tanto:

```text
cierre de ciclo
≠
referencia absoluta
```

---

### 5.5.28. Prior y cierre de ciclo cumplen funciones diferentes

#### Prior

- fija el sistema de referencia;
- elimina el gauge;
- aporta información absoluta.

#### Cierre de ciclo

- conecta zonas visitadas en momentos diferentes;
- corrige deriva;
- aumenta la rigidez interna;
- reduce inconsistencias relativas.

Ambos factores son complementarios.

---

### 5.5.29. Efecto sobre la función de coste

Sin prior:

$$
F_{\text{rel}}(X)
=
\sum_{(i,j)\in E}
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Con prior:

$$
F_{\text{anclado}}(X)
=
e_0^T\Omega_0e_0
+
F_{\text{rel}}(X)
$$

La primera función es invariante ante una transformación global común.

La segunda deja de serlo porque el prior está expresado en un marco fijo.

---

### 5.5.30. Visualización de la invariancia

Una demostración didáctica puede construir varias configuraciones:

```text
configuración A:
grafo en el origen

configuración B:
mismo grafo trasladado

configuración C:
mismo grafo trasladado y girado
```

Sin prior:

$$
F_{\text{rel}}(A)
=
F_{\text{rel}}(B)
=
F_{\text{rel}}(C)
$$

Con prior:

```text
solo la configuración compatible
con la referencia absoluta
mantiene el coste mínimo
```

---

### 5.5.31. Jacobiano y direcciones no observables

Al linealizar los residuos:

$$
e(X+\Delta X)
\approx
e(X)+J\Delta X
$$

las transformaciones globales infinitesimales producen direcciones de \(\Delta X\) que no modifican los residuos relativos.

Estas direcciones pertenecen al espacio nulo del jacobiano:

$$
Jv=0
$$

Representan los grados de libertad no observables.

---

### 5.5.32. Hessiana singular

En mínimos cuadrados:

$$
H\approx J^T\Omega J
$$

Si existe un vector no nulo \(v\) tal que:

$$
Jv=0
$$

entonces:

$$
Hv=0
$$

Por tanto, \(H\) tiene un espacio nulo y no es invertible.

Esto explica algebraicamente por qué el problema sin anclaje no tiene una solución única.

---

### 5.5.33. Sistema normal sin anclar

La actualización suele obtenerse mediante:

$$
H\Delta X=-g
$$

Si \(H\) es singular:

- puede no existir una solución única;
- un solucionador directo puede fallar;
- pueden aparecer advertencias numéricas;
- la actualización puede depender de regularizaciones implícitas;
- el resultado global puede variar arbitrariamente.

El problema no se resuelve simplemente aumentando el número de iteraciones.

---

### 5.5.34. Efecto del prior sobre la Hessiana

El prior añade información a las filas y columnas asociadas a la variable anclada.

Conceptualmente:

$$
H_{\text{total}}
=
H_{\text{relativo}}
+
H_{\text{prior}}
$$

Si el anclaje elimina todas las direcciones de gauge, la matriz puede adquirir rango completo.

Entonces el sistema tiene una solución local única respecto al marco elegido.

---

### 5.5.35. Anclaje mediante eliminación de variables

Si \(x_0\) se fija exactamente, sus componentes no necesitan aparecer como incógnitas.

El vector de actualización puede ser:

$$
\Delta X=
\begin{bmatrix}
\Delta x_1\\
\Delta x_2\\
\vdots\\
\Delta x_n
\end{bmatrix}
$$

en lugar de incluir \(\Delta x_0\).

Las restricciones conectadas a \(x_0\) siguen afectando al sistema, pero su valor se considera conocido.

---

### 5.5.36. Anclaje mediante un prior muy fuerte

Otra estrategia es usar una covarianza muy pequeña:

$$
\Sigma_0=\varepsilon I
$$

con \(\varepsilon\) pequeño.

Entonces:

$$
\Omega_0=
\frac{1}{\varepsilon}I
$$

El resultado se aproxima a una variable fija.

Sin embargo, pesos excesivamente grandes pueden producir problemas de escala y condicionamiento numérico.

---

### 5.5.37. No usar información infinita

En una implementación numérica no debe utilizarse literalmente:

$$
\Omega=\infty
$$

Las alternativas razonables son:

- fijar la variable;
- eliminar sus grados de libertad;
- usar una información finita coherente;
- reformular el sistema.

Un valor enorme elegido arbitrariamente puede dominar las demás restricciones y empeorar el condicionamiento.

---

### 5.5.38. Priors incoherentes

Dos priors pueden contradecirse.

Por ejemplo:

```text
prior A:
x₀ ≈ (0,0,0)

prior B:
x₀ ≈ (5,0,0)
```

Si ambos tienen gran información, el problema intenta encontrar un compromiso con coste alto.

Los priors no son órdenes mágicas independientes del modelo; también son mediciones y pueden contener errores.

---

### 5.5.39. Varios priors compatibles

Varios priors pueden ser útiles cuando representan observaciones absolutas reales:

- GPS en distintos instantes;
- balizas conocidas;
- landmarks cartografiados;
- orientación magnética;
- restricciones de altura.

La función total incluye todos sus términos:

$$
F(X)
=
\sum_{k\in P}
e_k^{\text{prior}\,T}
\Omega_k^{\text{prior}}
e_k^{\text{prior}}
+
\sum_{(i,j)\in E}
e_{ij}^T\Omega_{ij}e_{ij}
$$

---

### 5.5.40. Prior mínimo para elegir coordenadas

Cuando el objetivo es únicamente eliminar el gauge, basta elegir una referencia.

En un grafo 2D conectado puede fijarse completamente una pose:

```text
x₀ = (0,0,0)
```

Este prior no afirma necesariamente que exista un sensor absoluto.

Puede ser simplemente una convención de coordenadas.

---

### 5.5.41. Prior físico y prior de gauge

Conviene distinguir dos usos.

#### Prior de gauge

```text
elige una representación
entre soluciones equivalentes
```

Ejemplo:

```text
fijar la primera pose en el origen
```

#### Prior físico

```text
incorpora una observación absoluta real
con incertidumbre
```

Ejemplo:

```text
GPS, baliza o landmark conocido
```

El primer tipo define coordenadas.

El segundo añade información sobre el mundo.

---

### 5.5.42. Anclaje y marginalización

En sistemas incrementales pueden eliminarse variables antiguas mediante marginalización.

La información eliminada se resume en un nuevo factor prior sobre las variables restantes.

Por tanto, un prior también puede representar:

```text
información acumulada
procedente de variables que ya no están explícitas
```

Este prior suele ser denso y puede introducir correlaciones.

---

### 5.5.43. Errores comunes

#### Confundir prior con estimación inicial

Empezar en el origen no fija la variable.

#### Pensar que un cierre de ciclo elimina el gauge

Solo mejora la estructura relativa.

#### Fijar una pose y añadir además un prior contradictorio

Puede duplicar o distorsionar la restricción.

#### Usar un peso arbitrariamente enorme

Puede empeorar el condicionamiento.

#### Anclar una componente y olvidar otra desconectada

La segunda seguirá siendo singular.

#### Suponer que cualquier landmark fija una pose completa

Depende del modelo de observación.

#### Ignorar la incertidumbre de una referencia absoluta

GPS y balizas también tienen ruido.

#### Confundir mapa local con mapa global

Un mapa anclado en \(x_0\) puede seguir sin estar georreferenciado.

#### Eliminar demasiados grados de libertad

Puede imponerse una geometría absoluta que los sensores no justifican.

#### Interpretar el gauge como error físico

Las soluciones relacionadas por una transformación global pueden describir exactamente la misma situación relativa.

---

### 5.5.44. Preguntas de comprobación

1. ¿Por qué un grafo de restricciones relativas puede flotar?
2. ¿Qué transformaciones globales permanecen sin observar en \(SE(2)\)?
3. ¿Cuántos grados de libertad de gauge existen normalmente en \(SE(3)\)?
4. ¿Qué significa que dos soluciones sean equivalentes?
5. ¿Qué es un prior?
6. ¿Por qué se representa como un factor unario?
7. ¿Qué diferencia existe entre un prior y una restricción relativa?
8. ¿Qué diferencia existe entre un prior y una inicialización?
9. ¿Qué diferencia existe entre fijar una variable y añadir un prior blando?
10. ¿Qué representa la covarianza del prior?
11. ¿Qué ocurre al aumentar la información del prior?
12. ¿Por qué un cierre de ciclo no fija el sistema global?
13. ¿Cómo puede un landmark conocido anclar un grafo?
14. ¿Una única distancia a un landmark determina una pose completa?
15. ¿Qué componentes puede restringir un GPS?
16. ¿Cómo puede restringirse la orientación absoluta?
17. ¿Qué sucede en un grafo con componentes desconectadas?
18. ¿Qué significa \(Jv=0\)?
19. ¿Por qué la Hessiana puede ser singular?
20. ¿Cómo cambia la Hessiana al añadir un prior?
21. ¿Cómo puede eliminarse una pose fija del vector de incógnitas?
22. ¿Por qué no conviene utilizar información infinita?
23. ¿Qué ocurre cuando dos priors son incompatibles?
24. ¿Qué diferencia existe entre un prior de gauge y un prior físico?
25. ¿Por qué la marginalización puede producir un prior?
26. ¿Qué significa elegir la primera pose como origen?
27. ¿Un mapa local anclado está necesariamente georreferenciado?
28. ¿Qué debe comprobarse antes de afirmar que el gauge se ha eliminado?
29. ¿Cómo se reconoce numéricamente un sistema no anclado?
30. ¿Cómo se conecta este apartado con Pose Graph SLAM?

---

### 5.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_prior_anclaje_grafo.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/05_prior_anclaje_grafo.py)

El ejemplo construye un pose graph de cuatro poses en $SE(2)$ y compara:

```text
un grafo formado solo por restricciones relativas

el mismo grafo con un prior sobre la primera pose
```

También genera tres configuraciones globales:

```text
A:
configuración original

B:
configuración trasladada

C:
configuración rotada y trasladada
```

Las tres conservan la misma geometría interna y el mismo coste relativo. El prior rompe esa equivalencia y selecciona la configuración compatible con el sistema de referencia mundial.

Los datos deterministas son:

```python
    "x1": np.array([2.0, 0.35, np.deg2rad(12.0)], dtype=float),
    "x2": np.array([3.75, 1.55, np.deg2rad(36.0)], dtype=float),
    "x3": np.array([2.25, 3.10, np.deg2rad(82.0)], dtype=float),
}

ARISTAS_RELATIVAS = [
    ("x0", "x1", "odometría"),
    ("x1", "x2", "odometría"),
    ("x2", "x3", "odometría"),
    ("x3", "x0", "cierre de ciclo"),
]

SIGMAS_RELATIVAS = np.array(
    [0.18, 0.18, np.deg2rad(4.0)],
    dtype=float,
)

RUIDO_CIERRE = np.array(
    [0.08, -0.05, np.deg2rad(2.0)],
    dtype=float,
)

POSE_PRIOR = np.array([0.0, 0.0, 0.0], dtype=float)
SIGMAS_PRIOR = np.array(
    [0.10, 0.10, np.deg2rad(2.0)],
    dtype=float,
)

TRANSFORMACION_TRASLADADA = np.array(
    [3.40, 1.45, 0.0],
    dtype=float,
)

TRANSFORMACION_ROTADA = np.array(
    [-1.20, 2.35, np.deg2rad(35.0)],
    dtype=float,
)


```

Las poses base son:

| Pose | Posición $x$ | Posición $y$ | Orientación |
|---|---:|---:|---:|
| `x0` | `0.000 m` | `0.000 m` | `0.000°` |
| `x1` | `2.000 m` | `0.350 m` | `12.000°` |
| `x2` | `3.750 m` | `1.550 m` | `36.000°` |
| `x3` | `2.250 m` | `3.100 m` | `82.000°` |

Las restricciones son:

```text
x0 → x1:
odometría

x1 → x2:
odometría

x2 → x3:
odometría

x3 → x0:
cierre de ciclo
```

El cierre de ciclo incorpora un pequeño error determinista:

$$
\delta z_{30}
=
\begin{bmatrix}
0.08\\
-0.05\\
2^\circ
\end{bmatrix}
$$

Esto permite obtener un coste relativo pequeño, pero distinto de cero.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")

    return float((angulo + np.pi) % (2.0 * np.pi) - np.pi)
```

La orientación se normaliza al intervalo:

$$
[-\pi,\pi)
$$

Así, dos orientaciones equivalentes no generan residuos artificialmente grandes por atravesar el límite de $\pm\pi$.

---

#### Validación de poses

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose SE(2) representada por (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener (x, y, theta).")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    pose = pose.copy()
    pose[2] = normalizar_angulo(pose[2])
    return pose
```

Cada pose debe contener exactamente:

```text
x
y
theta
```

La función comprueba las dimensiones, rechaza valores no finitos y normaliza la orientación.

---

#### Conversión entre poses y matrices homogéneas

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    x, y, theta = validar_pose(pose)
    coseno = np.cos(theta)
    seno = np.sin(theta)

    return np.array(
        [
            [coseno, -seno, x],
            [seno, coseno, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea 3x3 en una pose SE(2)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La transformación debe ser una matriz 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La transformación debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila de una transformación SE(2) no es válida.")

    theta = np.arctan2(matriz[1, 0], matriz[0, 0])
    return np.array(
        [matriz[0, 2], matriz[1, 2], normalizar_angulo(theta)],
        dtype=float,
    )
```

Una pose:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

se representa mediante:

$$
T(x)=
\begin{bmatrix}
\cos\theta & -\sin\theta & p_x\\
\sin\theta & \cos\theta & p_y\\
0 & 0 & 1
\end{bmatrix}
$$

La representación homogénea permite componer e invertir transformaciones con operaciones matriciales.

---

#### Composición e inversión en $SE(2)$

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante matrices homogéneas."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose SE(2)."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

La composición se calcula mediante:

$$
T(x_a\oplus x_b)=T(x_a)T(x_b)
$$

La inversa de:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

es:

$$
T^{-1}=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Predicción y residuo relativos

```python
def calcular_prediccion_relativa(pose_i, pose_j):
    """Calcula la pose de x_j expresada en el sistema de x_i."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

```python
def calcular_residuo_relativo(medicion, prediccion):
    """Calcula el error SE(2): z_ij^-1 ⊕ (x_i^-1 ⊕ x_j)."""

    error = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    error[2] = normalizar_angulo(error[2])
    return error
```

La predicción de la medición entre dos poses es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo utilizado por cada arista es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

El vector resultante contiene dos errores de traslación y un error angular.

---

#### Transformación global de todo el grafo

```python
def aplicar_transformacion_global(poses, transformacion_global):
    """Aplica por la izquierda la misma transformación global a todas las poses."""

    transformacion_global = validar_pose(
        transformacion_global,
        "transformación global",
    )

    return {
        nombre: componer_poses_se2(transformacion_global, pose)
        for nombre, pose in poses.items()
    }
```

La misma transformación global $g$ se aplica a todas las poses:

$$
x_i'=g\oplus x_i
$$

Las predicciones relativas permanecen invariantes:

$$
(x_i')^{-1}\oplus x_j'
=
x_i^{-1}\oplus x_j
$$

Por tanto, trasladar o girar todo el grafo no modifica sus restricciones internas.

---

#### Covarianza e información

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Las desviaciones estándar deben ser positivas y finitas.")

    return np.diag(sigmas**2)
```

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la inversa de una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe ser una matriz 3x3.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.any(np.linalg.eigvalsh(covarianza) <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    informacion = np.linalg.inv(covarianza)

    if not np.allclose(
        covarianza @ informacion,
        np.eye(3),
        atol=1e-10,
    ):
        raise ValueError("La información no es la inversa de la covarianza.")

    return informacion
```

Las restricciones relativas utilizan las desviaciones estándar:

```text
sigma_x     = 0.18 m
sigma_y     = 0.18 m
sigma_theta = 4°
```

El prior utiliza:

```text
sigma_x     = 0.10 m
sigma_y     = 0.10 m
sigma_theta = 2°
```

La covarianza diagonal es:

$$
\Sigma
=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

La información es:

$$
\Omega=\Sigma^{-1}
$$

Para el prior se obtiene aproximadamente:

$$
\Sigma_0=
\begin{bmatrix}
0.010000000 & 0 & 0\\
0 & 0.010000000 & 0\\
0 & 0 & 0.001218470
\end{bmatrix}
$$

y:

$$
\operatorname{diag}(\Omega_0)
=
\begin{bmatrix}
100.000000\\
100.000000\\
820.701588
\end{bmatrix}
$$

---

#### Coste cuadrático ponderado

```python
def calcular_coste_ponderado(residuo, informacion):
    """Calcula e^T Omega e y evita negativos debidos a redondeo."""

    residuo = validar_pose(residuo, "residuo")
    informacion = np.asarray(informacion, dtype=float)

    if informacion.shape != (3, 3):
        raise ValueError("La información debe ser una matriz 3x3.")
    if not np.all(np.isfinite(informacion)):
        raise ValueError("La información debe contener valores finitos.")

    coste = float(residuo.T @ informacion @ residuo)

    if coste < -1e-10:
        raise ValueError("Un coste cuadrático no puede ser negativo.")

    return max(coste, 0.0)
```

Cada residuo aporta:

$$
F=e^T\Omega e
$$

La función también evita devolver valores negativos diminutos producidos únicamente por errores numéricos.

---

#### Creación de las mediciones relativas

```python
def crear_mediciones_relativas(poses):
    """Crea mediciones relativas deterministas a partir de las poses base."""

    mediciones = {}

    for origen, destino, sensor in ARISTAS_RELATIVAS:
        medicion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )

        if sensor == "cierre de ciclo":
            medicion = componer_poses_se2(medicion, RUIDO_CIERRE)

        mediciones[(origen, destino)] = medicion

    return mediciones
```

Para cada arista se calcula inicialmente:

$$
z_{ij}=x_i^{-1}\oplus x_j
$$

En el cierre de ciclo se compone además el ruido determinista definido al comienzo del script.

---

#### Residuos y coste relativo

```python
def calcular_residuos_relativos(graph, poses):
    """Evalúa todos los residuos de las aristas relativas del pose graph."""

    residuos = {}

    for _, _, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            continue

        origen = datos["origin"]
        destino = datos["target"]
        prediccion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )
        residuos[(origen, destino)] = calcular_residuo_relativo(
            datos["measurement"],
            prediccion,
        )

    return residuos
```

```python
def calcular_coste_relativo(graph, poses):
    """Suma los costes de todas las restricciones relativas."""

    residuos = calcular_residuos_relativos(graph, poses)
    contribuciones = {}

    for arista, residuo in residuos.items():
        informacion = graph.edges[arista]["information"]
        contribuciones[arista] = calcular_coste_ponderado(
            residuo,
            informacion,
        )

    return {
        "residuals": residuos,
        "contributions": contribuciones,
        "cost": float(sum(contribuciones.values())),
    }
```

El coste del grafo formado únicamente por restricciones relativas es:

$$
F_{\mathrm{rel}}(X)
=
\sum_{(i,j)\in E}
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Las contribuciones calculadas en la configuración base son:

| Arista | Coste |
|---|---:|
| `x0 → x1` | `0.000000000` |
| `x3 → x0` | `0.524691358` |
| `x1 → x2` | `0.000000000` |
| `x2 → x3` | `0.000000000` |
| **Total** | **`0.524691358`** |

Las tres configuraciones globales conservan exactamente este mismo total.

---

#### Residuo y coste del prior

```python
def calcular_residuo_prior(pose, pose_prior):
    """Calcula el residuo absoluto del prior en SE(2)."""

    residuo = componer_poses_se2(
        invertir_pose_se2(pose_prior),
        pose,
    )
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

```python
def calcular_coste_prior(pose, pose_prior, informacion_prior):
    """Calcula el término absoluto e_0^T Omega_0 e_0."""

    residuo = calcular_residuo_prior(pose, pose_prior)
    return {
        "residual": residuo,
        "cost": calcular_coste_ponderado(residuo, informacion_prior),
    }
```

El prior fija:

$$
z_0^{\mathrm{prior}}
=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

Su residuo es:

$$
e_0
=
\left(
z_0^{\mathrm{prior}}
\right)^{-1}
\oplus x_0
$$

y su coste:

$$
F_0=e_0^T\Omega_0e_0
$$

La configuración original satisface exactamente el prior. Las configuraciones desplazadas conservan el coste relativo, pero reciben una penalización absoluta.

---

#### Coste total

```python
def calcular_coste_total(
    graph,
    poses,
    pose_prior=None,
    informacion_prior=None,
):
    """Calcula coste relativo, coste del prior y coste total."""

    relativo = calcular_coste_relativo(graph, poses)

    if pose_prior is None or informacion_prior is None:
        prior = {
            "residual": np.zeros(3, dtype=float),
            "cost": 0.0,
        }
    else:
        prior = calcular_coste_prior(
            poses["x0"],
            pose_prior,
            informacion_prior,
        )

    return {
        "relative": relativo,
        "prior": prior,
        "total_cost": relativo["cost"] + prior["cost"],
    }
```

Sin prior:

$$
F_{\mathrm{total}}=F_{\mathrm{rel}}
$$

Con prior:

$$
F_{\mathrm{total}}
=
F_{\mathrm{rel}}
+
F_0
$$

La función devuelve por separado el resultado relativo, el resultado del prior y la suma total.

---

#### Creación del grafo sin prior

```python
def crear_grafo_sin_prior(poses_base):
    """Crea un pose graph conectado formado solo por restricciones relativas."""

    poses_base = {
        nombre: validar_pose(pose, nombre)
        for nombre, pose in poses_base.items()
    }
    mediciones = crear_mediciones_relativas(poses_base)
    covarianza = crear_covarianza_diagonal(SIGMAS_RELATIVAS)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.Graph()
    graph.graph["name"] = "Pose graph relativo sin prior"
    graph.graph["gauge_dof_expected"] = 3
    graph.graph["reference_frame"] = "no fijado"

    for nombre, pose in poses_base.items():
        graph.add_node(
            nombre,
            node_type="pose",
            dimension=3,
            estimate=pose.copy(),
            label=nombre,
        )

    for origen, destino, sensor in ARISTAS_RELATIVAS:
        graph.add_edge(
            origen,
            destino,
            edge_type="relative_pose",
            origin=origen,
            target=destino,
            sensor=sensor,
            measurement=mediciones[(origen, destino)].copy(),
            covariance=covarianza.copy(),
            information=informacion.copy(),
            residual_model="z_ij^-1 ⊕ (x_i^-1 ⊕ x_j)",
            cost_model="e_ij.T @ Omega_ij @ e_ij",
        )

    return graph
```

El pose graph contiene cuatro nodos:

```text
x0
x1
x2
x3
```

y cuatro restricciones:

```text
x0 ── x1
x1 ── x2
x2 ── x3
x3 ── x0
```

Cada nodo almacena:

```text
node_type = pose
dimension = 3
estimate
label
```

Cada arista almacena:

```text
edge_type = relative_pose
origin
target
sensor
measurement
covariance
information
residual_model
cost_model
```

El grafo declara que espera tres grados de libertad de gauge y que su sistema de referencia todavía no está fijado.

---

#### Adición del factor prior

```python
def agregar_prior_al_grafo(
    graph,
    pose_prior,
    sigmas_prior,
):
    """Devuelve una copia del pose graph con un factor prior sobre x0."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("Se esperaba un nx.Graph no dirigido.")
    if "x0" not in graph:
        raise ValueError("El grafo debe contener la pose x0.")

    pose_prior = validar_pose(pose_prior, "pose prior")
    covarianza = crear_covarianza_diagonal(sigmas_prior)
    informacion = calcular_matriz_informacion(covarianza)

    anchored = graph.copy()
    anchored.graph["name"] = "Pose graph con prior sobre x0"
    anchored.graph["reference_frame"] = "definido por el prior"
    anchored.graph["prior_node"] = "prior_x0"

    anchored.add_node(
        "prior_x0",
        node_type="prior_factor",
        dimension=3,
        label="prior x0",
        measurement=pose_prior.copy(),
        covariance=covarianza.copy(),
        information=informacion.copy(),
        factor_type="unary_prior",
    )
    anchored.add_edge(
        "prior_x0",
        "x0",
        edge_type="prior",
        measurement=pose_prior.copy(),
        covariance=covarianza.copy(),
        information=informacion.copy(),
        residual_model="prior^-1 ⊕ x0",
        cost_model="e_0.T @ Omega_0 @ e_0",
    )

    return anchored
```

El grafo anclado añade:

```text
prior_x0 ── x0
```

El nuevo nodo tiene tipo:

```text
prior_factor
```

y la arista utiliza:

```text
residual_model = prior^-1 ⊕ x0
cost_model     = e_0.T @ Omega_0 @ e_0
```

El grado del factor es uno, por lo que representa una restricción unaria.

---

#### Lectura del prior almacenado

```python
def obtener_datos_prior(graph_with_prior):
    """Extrae la medición y la información del factor prior."""

    if "prior_x0" not in graph_with_prior:
        raise ValueError("El grafo anclado no contiene el factor prior_x0.")

    datos = graph_with_prior.nodes["prior_x0"]
    return datos["measurement"], datos["information"]
```

La medición absoluta y su información se recuperan desde el propio factor, de modo que los cálculos posteriores usan los datos almacenados en el grafo.

---

#### Vector de variables

```python
def obtener_nombres_poses(graph):
    """Devuelve los nodos pose ordenados por su índice numérico."""

    nombres = [
        nodo
        for nodo, datos in graph.nodes(data=True)
        if datos.get("node_type") == "pose"
    ]
    return sorted(nombres, key=lambda nombre: int(nombre[1:]))
```

```python
def poses_a_vector(poses, nombres):
    """Apila las poses en un único vector de optimización."""

    return np.concatenate(
        [validar_pose(poses[nombre], nombre) for nombre in nombres]
    )
```

```python
def vector_a_poses(vector, nombres):
    """Reconstruye el diccionario de poses desde el vector apilado."""

    vector = np.asarray(vector, dtype=float)

    if vector.shape != (3 * len(nombres),):
        raise ValueError("El vector no coincide con el número de poses.")

    poses = {}
    for indice, nombre in enumerate(nombres):
        pose = vector[3 * indice : 3 * indice + 3].copy()
        pose[2] = normalizar_angulo(pose[2])
        poses[nombre] = pose

    return poses
```

Las poses se ordenan como:

```text
x0, x1, x2, x3
```

y se apilan en un vector de doce componentes:

$$
X\in\mathbb{R}^{12}
$$

La operación inversa reconstruye el diccionario de poses y vuelve a normalizar los ángulos.

---

#### Residuos ponderados

```python
def raiz_informacion(informacion):
    """Devuelve L^T para que ||L^T e||² = e^T Omega e."""

    informacion = np.asarray(informacion, dtype=float)
    return np.linalg.cholesky(informacion).T
```

```python
def construir_vector_residuos_ponderados(
    graph,
    poses,
    incluir_prior=False,
):
    """Apila residuos relativos y, opcionalmente, el residuo del prior."""

    valores = []

    for _, _, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            continue

        origen = datos["origin"]
        destino = datos["target"]
        prediccion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )
        residuo = calcular_residuo_relativo(
            datos["measurement"],
            prediccion,
        )
        valores.append(raiz_informacion(datos["information"]) @ residuo)

    if incluir_prior:
        pose_prior, informacion_prior = obtener_datos_prior(graph)
        residuo_prior = calcular_residuo_prior(poses["x0"], pose_prior)
        valores.append(raiz_informacion(informacion_prior) @ residuo_prior)

    if not valores:
        return np.empty(0, dtype=float)

    return np.concatenate(valores)
```

Mediante Cholesky:

$$
\Omega=LL^T
$$

se cumple:

$$
\lVert L^Te\rVert^2=e^T\Omega e
$$

Sin prior se apilan cuatro residuos de tres componentes:

$$
r_{\mathrm{sin}}\in\mathbb{R}^{12}
$$

Con prior se añaden tres componentes:

$$
r_{\mathrm{con}}\in\mathbb{R}^{15}
$$

---

#### Jacobiano numérico

```python
def construir_jacobiano_numerico(
    graph,
    poses,
    incluir_prior=False,
    epsilon=1e-7,
):
    """Calcula por diferencias centrales el jacobiano de los residuos."""

    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    nombres = obtener_nombres_poses(graph)
    vector = poses_a_vector(poses, nombres)
    referencia = construir_vector_residuos_ponderados(
        graph,
        poses,
        incluir_prior=incluir_prior,
    )
    jacobiano = np.zeros((referencia.size, vector.size), dtype=float)

    for columna in range(vector.size):
        positivo = vector.copy()
        negativo = vector.copy()
        positivo[columna] += epsilon
        negativo[columna] -= epsilon

        poses_positivas = vector_a_poses(positivo, nombres)
        poses_negativas = vector_a_poses(negativo, nombres)

        residual_positivo = construir_vector_residuos_ponderados(
            graph,
            poses_positivas,
            incluir_prior=incluir_prior,
        )
        residual_negativo = construir_vector_residuos_ponderados(
            graph,
            poses_negativas,
            incluir_prior=incluir_prior,
        )

        jacobiano[:, columna] = (
            residual_positivo - residual_negativo
        ) / (2.0 * epsilon)

    return jacobiano
```

Cada columna se aproxima mediante diferencias centrales:

$$
J_{:,k}
\approx
\frac{
r(X+\varepsilon e_k)
-
r(X-\varepsilon e_k)
}{
2\varepsilon
}
$$

Se utiliza:

```text
epsilon = 1e-7
```

Los tamaños calculados son:

```text
sin prior:
J = 12 × 12

con prior:
J = 15 × 12
```

---

#### Direcciones de gauge

```python
def construir_direcciones_gauge(poses, nombres):
    """Construye traslación x, traslación y y rotación global infinitesimal."""

    numero_variables = 3 * len(nombres)
    traslacion_x = np.zeros(numero_variables, dtype=float)
    traslacion_y = np.zeros(numero_variables, dtype=float)
    rotacion = np.zeros(numero_variables, dtype=float)

    for indice, nombre in enumerate(nombres):
        x, y, _ = poses[nombre]
        traslacion_x[3 * indice] = 1.0
        traslacion_y[3 * indice + 1] = 1.0
        rotacion[3 * indice] = -y
        rotacion[3 * indice + 1] = x
        rotacion[3 * indice + 2] = 1.0

    return {
        "translation_x": traslacion_x,
        "translation_y": traslacion_y,
        "rotation": rotacion,
    }
```

Se construyen explícitamente tres perturbaciones infinitesimales:

```text
translation_x
translation_y
rotation
```

Para la rotación global, cada posición recibe:

$$
\delta p_i=
\begin{bmatrix}
-y_i\\
x_i
\end{bmatrix}
$$

y cada orientación:

$$
\delta\theta_i=1
$$

Estas tres direcciones representan las dos traslaciones y la rotación global de un pose graph 2D.

---

#### Rango, nulidad y Hessiana

```python
def analizar_rango_y_nulidad(jacobiano, tolerancia=1e-5):
    """Calcula rango, nulidad, Hessiana aproximada y valores singulares."""

    jacobiano = np.asarray(jacobiano, dtype=float)

    if jacobiano.ndim != 2:
        raise ValueError("El jacobiano debe ser bidimensional.")

    singulares = np.linalg.svd(jacobiano, compute_uv=False)
    rango = int(np.sum(singulares > tolerancia))
    nulidad = int(jacobiano.shape[1] - rango)
    hessiana = jacobiano.T @ jacobiano
    autovalores_hessiana = np.linalg.eigvalsh(hessiana)

    return {
        "shape": jacobiano.shape,
        "rank": rango,
        "nullity": nulidad,
        "singular_values": singulares,
        "hessian": hessiana,
        "hessian_eigenvalues": autovalores_hessiana,
        "condition_nonzero": float(
            singulares[0] / singulares[rango - 1]
        ) if rango > 0 else float("inf"),
    }
```

El rango se calcula a partir de los valores singulares.

La nulidad es:

$$
\operatorname{nulidad}(J)
=
n-\operatorname{rango}(J)
$$

También se construye la Hessiana aproximada:

$$
H=J^TJ
$$

Los resultados son:

| Situación | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(12, 12)` | `9` | `3` |
| Con prior | `(15, 12)` | `12` | `0` |

El sistema relativo pierde exactamente tres grados de libertad. El prior completo recupera el rango total.

---

#### Análisis de observabilidad

```python
def analizar_observabilidad(graph_without_prior, graph_with_prior, poses):
    """Compara rango y espacio nulo antes y después de añadir el prior."""

    jacobiano_sin = construir_jacobiano_numerico(
        graph_without_prior,
        poses,
        incluir_prior=False,
    )
    jacobiano_con = construir_jacobiano_numerico(
        graph_with_prior,
        poses,
        incluir_prior=True,
    )

    analisis_sin = analizar_rango_y_nulidad(jacobiano_sin)
    analisis_con = analizar_rango_y_nulidad(jacobiano_con)

    nombres = obtener_nombres_poses(graph_without_prior)
    direcciones = construir_direcciones_gauge(poses, nombres)
    normas = {
        nombre: float(np.linalg.norm(jacobiano_sin @ direccion))
        for nombre, direccion in direcciones.items()
    }

    return {
        "jacobian_without_prior": jacobiano_sin,
        "jacobian_with_prior": jacobiano_con,
        "without_prior": analisis_sin,
        "with_prior": analisis_con,
        "gauge_directions": direcciones,
        "gauge_projection_norms": normas,
    }
```

La función comprueba que las direcciones globales pertenecen al espacio nulo:

$$
J_{\mathrm{sin}}v\approx0
$$

Los resultados son:

| Dirección | $\lVert Jv\rVert$ |
|---|---:|
| `translation_x` | `1.748055232613e-08` |
| `translation_y` | `2.835903879455e-08` |
| `rotation` | `1.966932712020e-07` |

Los valores cercanos a cero demuestran que esas perturbaciones no cambian los residuos relativos.

---

#### Configuraciones equivalentes

```python
def crear_configuraciones_equivalentes(
    graph_without_prior,
    graph_with_prior,
    poses_base,
):
    """Crea tres copias globales del mismo pose graph y evalúa sus costes."""

    pose_prior, informacion_prior = obtener_datos_prior(graph_with_prior)
    especificaciones = [
        (
            "A",
            "Original",
            np.array([0.0, 0.0, 0.0], dtype=float),
        ),
        (
            "B",
            "Trasladada",
            TRANSFORMACION_TRASLADADA,
        ),
        (
            "C",
            "Rotada y trasladada",
            TRANSFORMACION_ROTADA,
        ),
    ]

    configuraciones = []

    for identificador, nombre, transformacion in especificaciones:
        poses = aplicar_transformacion_global(poses_base, transformacion)
        sin_prior = calcular_coste_total(graph_without_prior, poses)
        con_prior = calcular_coste_total(
            graph_without_prior,
            poses,
            pose_prior=pose_prior,
            informacion_prior=informacion_prior,
        )

        configuraciones.append(
            {
                "id": identificador,
                "name": nombre,
                "transform": transformacion.copy(),
                "poses": poses,
                "relative_cost": sin_prior["relative"]["cost"],
                "prior_residual": con_prior["prior"]["residual"],
                "prior_cost": con_prior["prior"]["cost"],
                "total_cost": con_prior["total_cost"],
            }
        )

    return configuraciones
```

Las transformaciones utilizadas son:

```text
A:
(0.0 m, 0.0 m, 0°)

B:
(3.4 m, 1.45 m, 0°)

C:
(-1.2 m, 2.35 m, 35°)
```

Los costes calculados son:

| Configuración | Descripción | Transformación global | Coste relativo | Coste del prior | Coste total |
|---|---|---|---:|---:|---:|
| `A` | Original | `(0.000000, 0.000000, 0.000000°)` | `0.524691358` | `0.000000` | `0.524691` |
| `B` | Trasladada | `(3.400000, 1.450000, 0.000000°)` | `0.524691358` | `1366.250000` | `1366.774691` |
| `C` | Rotada y trasladada | `(-1.200000, 2.350000, 35.000000°)` | `0.524691358` | `1002.500000` | `1003.024691` |

La tabla demuestra que:

```text
el coste relativo no cambia

el prior selecciona una referencia global
```

---

#### Evaluación de transformaciones intermedias

```python
def evaluar_transformacion_dinamica(
    graph_without_prior,
    graph_with_prior,
    poses_base,
    transformacion,
):
    """Evalúa una transformación global intermedia para la animación."""

    poses = aplicar_transformacion_global(poses_base, transformacion)
    pose_prior, informacion_prior = obtener_datos_prior(graph_with_prior)
    evaluacion = calcular_coste_total(
        graph_without_prior,
        poses,
        pose_prior=pose_prior,
        informacion_prior=informacion_prior,
    )

    return {
        "transform": transformacion.copy(),
        "poses": poses,
        "relative_cost": evaluacion["relative"]["cost"],
        "prior_residual": evaluacion["prior"]["residual"],
        "prior_cost": evaluacion["prior"]["cost"],
        "total_cost": evaluacion["total_cost"],
    }
```

La función permite estudiar cualquier transformación global intermedia y devuelve:

```text
poses transformadas
coste relativo
residuo del prior
coste del prior
coste total
```

Aunque estos valores se usan posteriormente en la demostración visual, todo el cálculo pertenece al script principal.

---

#### Validación del grafo relativo

```python
def validar_grafo_sin_prior(graph):
    """Valida la estructura y las matrices del pose graph relativo."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El pose graph debe ser un nx.Graph no dirigido.")

    expected_nodes = set(POSES_BASE)
    if set(graph.nodes()) != expected_nodes:
        raise ValueError("El grafo sin prior debe contener x0, x1, x2 y x3.")
    if not nx.is_connected(graph):
        raise ValueError("El pose graph relativo debe ser conectado.")
    if graph.number_of_edges() != len(ARISTAS_RELATIVAS):
        raise ValueError("El número de restricciones relativas es incorrecto.")

    for node in expected_nodes:
        if graph.nodes[node].get("node_type") != "pose":
            raise ValueError(f"{node} debe representar una pose.")
        validar_pose(graph.nodes[node]["estimate"], node)

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            raise ValueError("El grafo sin prior solo puede contener aristas relativas.")
        if datos.get("origin") not in expected_nodes or datos.get("target") not in expected_nodes:
            raise ValueError("La orientación almacenada de una arista no es válida.")
        validar_pose(datos["measurement"], "medición relativa")
        covarianza = np.asarray(datos["covariance"], dtype=float)
        informacion = np.asarray(datos["information"], dtype=float)
        if not np.allclose(
            covarianza @ informacion,
            np.eye(3),
            atol=1e-10,
        ):
            raise ValueError("Sigma Omega debe ser aproximadamente la identidad.")
```

Se comprueba:

- que el grafo sea no dirigido;
- que contenga exactamente cuatro poses;
- que sea conectado;
- que tenga cuatro restricciones;
- que todas las poses y mediciones sean válidas;
- que todas las aristas sean relativas;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

---

#### Validación del grafo con prior

```python
def validar_grafo_con_prior(graph):
    """Valida el factor unario y su conexión con x0."""

    if "prior_x0" not in graph:
        raise ValueError("Falta el factor prior_x0.")
    if graph.nodes["prior_x0"].get("node_type") != "prior_factor":
        raise ValueError("prior_x0 debe ser un factor prior.")
    if not graph.has_edge("prior_x0", "x0"):
        raise ValueError("El factor prior debe estar conectado a x0.")
    if graph.degree("prior_x0") != 1:
        raise ValueError("Un factor prior debe ser unario.")

    datos = graph.edges["prior_x0", "x0"]
    if datos.get("edge_type") != "prior":
        raise ValueError("La arista del factor debe tener tipo prior.")

    pose_prior, informacion = obtener_datos_prior(graph)
    validar_pose(pose_prior, "pose prior")
    if np.any(np.linalg.eigvalsh(informacion) <= 0.0):
        raise ValueError("La información del prior debe ser definida positiva.")
```

El factor prior debe:

- existir;
- tener tipo `prior_factor`;
- estar conectado con `x0`;
- tener grado uno;
- contener una información definida positiva.

---

#### Validación de la invariancia global

```python
def validar_invariancia_global(graph, configurations, tolerancia=1e-8):
    """Comprueba que todas las copias tengan el mismo coste relativo."""

    costes = [configuracion["relative_cost"] for configuracion in configurations]

    if not np.allclose(costes, costes[0], atol=tolerancia, rtol=0.0):
        raise ValueError("El coste relativo cambió bajo una transformación global.")

    reference = configurations[0]["poses"]

    for configuration in configurations[1:]:
        for origen, destino, _ in ARISTAS_RELATIVAS:
            prediccion_referencia = calcular_prediccion_relativa(
                reference[origen],
                reference[destino],
            )
            prediccion_transformada = calcular_prediccion_relativa(
                configuration["poses"][origen],
                configuration["poses"][destino],
            )

            if not np.allclose(
                prediccion_referencia,
                prediccion_transformada,
                atol=1e-9,
            ):
                raise ValueError(
                    "Una predicción relativa cambió al mover todo el grafo."
                )
```

La función exige:

$$
F_{\mathrm{rel}}(A)
=
F_{\mathrm{rel}}(B)
=
F_{\mathrm{rel}}(C)
$$

Además, compara arista por arista las predicciones relativas antes y después de transformar el grafo.

---

#### Validación del anclaje

```python
def validar_anclaje(configurations, observability):
    """Comprueba que el prior seleccione la configuración de referencia."""

    original, translated, rotated = configurations

    if original["prior_cost"] > 1e-10:
        raise ValueError("La configuración original debe satisfacer el prior.")
    if translated["prior_cost"] <= original["prior_cost"]:
        raise ValueError("La configuración trasladada debe incumplir el prior.")
    if rotated["prior_cost"] <= original["prior_cost"]:
        raise ValueError("La configuración rotada debe incumplir el prior.")

    if observability["without_prior"]["nullity"] != 3:
        raise ValueError("El grafo SE(2) sin prior debe tener nulidad tres.")
    if observability["with_prior"]["nullity"] != 0:
        raise ValueError("El prior completo debe eliminar la nulidad global.")

    for nombre, norma in observability["gauge_projection_norms"].items():
        if norma > 2e-5:
            raise ValueError(
                f"La dirección de gauge {nombre} no pertenece al espacio nulo."
            )
```

Se comprueba que:

```text
A satisface el prior

B incumple el prior

C incumple el prior

nulidad sin prior = 3

nulidad con prior = 0
```

También se verifica que las tres direcciones construidas pertenezcan numéricamente al espacio nulo del jacobiano relativo.

---

#### Validación completa

```python
def validar_resultados(
    graph_without_prior,
    graph_with_prior,
    configurations,
    observability,
    states,
):
    """Ejecuta todas las comprobaciones matemáticas y didácticas."""

    validar_grafo_sin_prior(graph_without_prior)
    validar_grafo_con_prior(graph_with_prior)
    validar_invariancia_global(graph_without_prior, configurations)
    validar_anclaje(configurations, observability)

    if len(states) < 50:
        raise ValueError("La demostración debe contener al menos cincuenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if not states[-1].get("show_prior"):
        raise ValueError("La imagen final debe mostrar el factor prior.")
    if not states[-1].get("show_rank_with"):
        raise ValueError("La imagen final debe mostrar el rango con prior.")
```

La validación final reúne las comprobaciones estructurales, geométricas y numéricas.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Poses | `4` |
| Restricciones relativas | `4` |
| Nodos sin prior | `4` |
| Nodos con prior | `5` |
| Aristas sin prior | `4` |
| Aristas con prior | `5` |
| Estados de la demostración | `65` |
| Coste relativo común | `0.524691358` |
| Rango sin prior | `9` |
| Nulidad sin prior | `3` |
| Rango con prior | `12` |
| Nulidad con prior | `0` |

La idea central del código es:

```text
las restricciones relativas fijan la forma

una transformación global común
no altera esa forma

sin prior existen tres libertades globales

el factor prior fija el marco
y elimina la nulidad
```

---

### 5.5.46. Resultado visual

![Priors y anclaje del grafo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/05_prior_anclaje_grafo.png)

La imagen compara el pose graph sin prior y con prior.

En el panel **sin prior** aparecen tres copias de la misma geometría:

```text
A:
original

B:
trasladada

C:
rotada y trasladada
```

Las tres poseen:

- las mismas restricciones relativas;
- las mismas predicciones;
- los mismos residuos;
- el mismo coste relativo;
- distinta posición y orientación global.

El panel indica:

```text
rango = 9
nulidad = 3
```

Las tres direcciones no observables son:

```text
traslación global en x
traslación global en y
rotación global
```

En el panel **con prior**, el factor `prior_x0` se conecta únicamente a `x0` y define:

```text
x0 = (0 m, 0 m, 0°)
```

La configuración original tiene coste de prior cero. Las copias trasladada y rotada mantienen el mismo coste relativo, pero reciben una penalización absoluta elevada.

El sistema pasa a:

```text
rango = 12
nulidad = 0
```

La figura permite distinguir:

```text
coste relativo:
coherencia interna del grafo

coste del prior:
compatibilidad con el sistema mundial
```

También conecta el anclaje con GPS, landmarks conocidos, rumbo absoluto y Pose Graph SLAM.

---

### 5.5.47. Vídeo o demostración visual

[05_prior_anclaje_grafo.webm](https://github.com/user-attachments/assets/3d53cd01-da50-4206-bfd5-2d039adaaca2)

El vídeo recoge toda la demostración desde la creación del grafo hasta su anclaje final.

La secuencia comienza añadiendo las poses:

```text
x0
x1
x2
x3
```

Después se incorporan:

```text
tres restricciones de odometría
un cierre de ciclo
```

Una vez construida la geometría se muestra el coste relativo:


$$
F_{\mathrm{rel}}
=
0.524691358
$$

A continuación, todas las poses se trasladan juntas.

Durante este movimiento:

```text
cambian las coordenadas globales

no cambian las relaciones entre poses

no cambia el coste relativo
```

Después se aplica una rotación y una traslación globales, verificando de nuevo:

$$
(x_i')^{-1}\oplus x_j'
=
x_i^{-1}\oplus x_j
$$

La animación presenta las tres configuraciones equivalentes y las tres libertades de gauge de $SE(2)$:

```text
tx
ty
rotación
```

El jacobiano sin prior muestra:

```text
forma   = (12, 12)
rango   = 9
nulidad = 3
```

Después aparece el factor:

```text
prior_x0
```

conectado a `x0`.

El prior establece:

$$
x_0=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

La configuración original mantiene:

```text
coste del prior = 0
```

Las otras configuraciones pasan a tener:


```text
configuración B:
Fprior = 1366.250000

configuración C:
Fprior = 1002.500000
```

El vídeo permite observar que el coste relativo sigue siendo idéntico, pero el coste total deja de ser invariante.

Finalmente se compara:

```text
sin prior:
rango 9
nulidad 3

con prior:
rango 12
nulidad 0
```

La demostración termina conectando el prior con:

- el origen local del mapa;
- una pose inicial fijada;
- GPS;
- landmarks conocidos;
- rumbo absoluto;
- Pose Graph SLAM.

La idea final es:

```text
las aristas relativas fijan la forma

el prior fija el marco global

sin prior el grafo puede flotar

con prior la solución queda expresada
en coordenadas concretas
```

---

### 5.5.48. Resumen rápido

- Las restricciones relativas no determinan la posición global del grafo.
- Un grafo conectado de poses 2D suele tener tres grados de libertad de gauge.
- Estos grados corresponden a dos traslaciones y una rotación.
- Todas las poses pueden transformarse juntas sin cambiar los residuos relativos.
- Las soluciones relacionadas globalmente son equivalentes.
- El grafo puede conservar su forma y seguir flotando.
- Un prior aporta información absoluta.
- Un prior sobre una pose es un factor unario.
- Un prior completo puede fijar posición y orientación.
- Un prior parcial solo restringe algunas componentes.
- Un prior duro fija una variable exactamente.
- Un prior blando utiliza una covarianza finita.
- Una estimación inicial no sustituye a un prior.
- El origen del mapa puede elegirse fijando la primera pose.
- Un mapa local anclado no está necesariamente georreferenciado.
- Un landmark conocido puede transmitir información absoluta.
- El efecto del landmark depende del modelo de observación.
- GPS suele restringir posición, pero no siempre orientación.
- Una brújula puede aportar rumbo absoluto.
- Cada componente desconectada posee su propio gauge.
- Un cierre de ciclo mejora la consistencia, pero no fija el mundo.
- El prior añade un término a la función de coste.
- Sin prior, el coste es invariante ante una transformación global.
- Las direcciones de gauge pertenecen al espacio nulo del jacobiano.
- La Hessiana puede ser singular.
- Fijar una variable elimina sus grados de libertad del sistema.
- Un prior fuerte puede aproximar un anclaje duro.
- No debe utilizarse información literalmente infinita.
- Priors incompatibles producen compromisos y coste alto.
- Varios priors físicos pueden fusionarse según sus incertidumbres.
- Un prior de gauge puede ser solo una convención de coordenadas.
- Un prior físico representa una observación absoluta.
- La marginalización puede crear nuevos factores prior.
- En Pose Graph SLAM suele fijarse la primera pose.
- El anclaje convierte una familia de soluciones equivalentes en una representación concreta.

---

### 5.5.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce restricciones relativas y factores |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Permite construir el residuo del prior |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | El prior añade un término absoluto al coste global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | La información del prior determina su rigidez |
| Pose Graph SLAM | Suele anclar la primera pose para eliminar el gauge |
| Origen del mapa | El prior define las coordenadas en las que se expresa la trayectoria |
| Landmarks conocidos | Pueden aportar referencias absolutas |
| GPS | Añade factores de posición global |
| Brújula e IMU | Pueden aportar orientación absoluta |
| Cierres de ciclo | Corrigen la geometría relativa, pero no sustituyen al prior |
| Espacio nulo | Describe las direcciones no observables |
| Hessiana | Resulta singular cuando el gauge no está fijado |
| Optimización no lineal | Necesita un sistema suficientemente restringido |
| Marginalización | Puede producir factores prior sobre variables restantes |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Combina priors, odometría, observaciones y cierres de ciclo |

---

### 5.5.50. Siguiente lectura recomendada

Después de comprender los priors, la continuidad natural es:

```text
restricciones relativas
→ libertad global
→ espacio nulo
→ prior
→ sistema de referencia
→ Hessiana con rango suficiente
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **Observabilidad y espacio nulo**  
   Para estudiar qué combinaciones de variables pueden determinarse realmente.

2. **Jacobianos y linealización**  
   Para ver cómo aparecen las direcciones de gauge en el sistema lineal.

3. **Gauss-Newton y Levenberg–Marquardt**  
   Para resolver el sistema una vez anclado.

4. **Landmarks conocidos y GPS**  
   Para introducir priors físicos con incertidumbre.

5. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para combinar el prior con todas las restricciones de una trayectoria.

> **Idea de continuidad:**  
> Las aristas relativas determinan la forma del mapa, pero no el marco en el que se expresa. Un prior elimina esa ambigüedad y convierte una familia de soluciones equivalentes en una representación concreta.

---

<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

En los apartados anteriores se ha visto cómo construir residuos, ponderarlos mediante matrices de información y fijar el sistema de referencia con un prior.

El siguiente paso consiste en encontrar los valores de las variables que minimizan el coste total.

En algunos problemas sencillos, el mínimo puede calcularse mediante una fórmula cerrada. Sin embargo, en SLAM aparecen:

- rotaciones;
- composiciones de poses;
- proyecciones de cámara;
- distancias;
- transformaciones entre sistemas de referencia;
- modelos de sensores no lineales.

Por ello, la función de coste suele ser no lineal.

```text
problema lineal
→ puede resolverse directamente

problema no lineal
→ se aproxima localmente
→ se calcula una actualización
→ se repite el proceso
```

La idea general es:

$$
x^{(0)}
\rightarrow
x^{(1)}
\rightarrow
x^{(2)}
\rightarrow
\cdots
\rightarrow
x^*
$$

donde cada nueva estimación intenta reducir:

$$
F(x)
=
\sum_k
e_k(x)^T
\Omega_k
e_k(x)
$$

```mermaid
flowchart LR
    A["Estimación inicial x⁽⁰⁾"]
    B["Calcular residuos"]
    C["Calcular coste"]
    D["Linealizar"]
    E["Resolver actualización Δx"]
    F["Actualizar x ← x ⊕ Δx"]
    G{"¿Convergencia?"}
    H["Solución final"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G -- "No" --> B
    G -- "Sí" --> H

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam"
```

---

### 5.6.1. Idea central

La optimización no lineal no intenta resolver todo el problema de una sola vez.

Trabaja de forma iterativa:

1. parte de una estimación inicial;
2. calcula el error actual;
3. aproxima localmente el problema;
4. obtiene una corrección;
5. actualiza las variables;
6. vuelve a evaluar el coste;
7. repite hasta converger.

La aproximación local suele ser válida únicamente cerca de la estimación actual.

---

### 5.6.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir un problema lineal de uno no lineal;
2. reconocer funciones de coste no lineales;
3. interpretar una estimación inicial;
4. entender qué significa iterar;
5. construir residuos para un ajuste de curva;
6. definir una función objetivo;
7. interpretar la superficie de coste;
8. comprender la linealización local;
9. utilizar una expansión de Taylor de primer orden;
10. interpretar el jacobiano;
11. relacionar jacobiano y sensibilidad;
12. construir un sistema lineal aproximado;
13. interpretar el vector de incremento;
14. entender la actualización de parámetros;
15. interpretar descenso del coste;
16. distinguir convergencia y divergencia;
17. definir criterios de parada;
18. comprender el método de descenso por gradiente;
19. comprender la idea de Newton;
20. comprender Gauss-Newton;
21. comprender Levenberg-Marquardt;
22. interpretar amortiguación o *damping*;
23. reconocer la importancia de la inicialización;
24. reconocer mínimos locales;
25. reconocer regiones planas;
26. reconocer problemas mal condicionados;
27. interpretar el tamaño del paso;
28. distinguir paso aceptado y rechazado;
29. comprender el papel de la matriz Hessiana;
30. reconocer la aproximación \(J^T\Omega J\);
31. interpretar el gradiente \(J^T\Omega e\);
32. entender el efecto de los pesos;
33. reconocer la necesidad de normalizar escalas;
34. interpretar curvas de coste por iteración;
35. comprobar que el coste disminuye;
36. detectar oscilaciones;
37. detectar pasos demasiado grandes;
38. detectar convergencia lenta;
39. comprender el ajuste de curvas;
40. conectar el ajuste de curvas con SLAM;
41. interpretar una actualización en poses;
42. reconocer la diferencia entre suma y composición;
43. comprender la retractación sobre variedades;
44. entender por qué las rotaciones requieren cuidado;
45. distinguir error geométrico y error algebraico;
46. reconocer el papel de los priors;
47. conectar el método con Gauss-Newton;
48. conectar el método con Levenberg-Marquardt;
49. conectar el método con Graph SLAM;
50. interpretar el resultado final de una optimización iterativa.

---

### 5.6.3. Problema lineal

Un modelo es lineal en sus parámetros cuando puede escribirse como:

$$
y=Ax
$$

o, con un término independiente:

$$
y=Ax+b
$$

En mínimos cuadrados lineales se busca:

$$
x^*
=
\arg\min_x
\lVert Ax-b\rVert^2
$$

Las ecuaciones normales son:

$$
A^TAx=A^Tb
$$

Si el sistema está bien condicionado y tiene rango suficiente, puede resolverse directamente.

---

### 5.6.4. Problema no lineal

Un problema es no lineal cuando el modelo depende de los parámetros de forma no lineal.

Ejemplos:

$$
y=a\sin(bx+c)
$$

$$
y=ae^{bx}
$$

$$
y=\frac{a}{1+e^{-b(x-c)}}
$$

$$
z_{ij}\approx x_i^{-1}\oplus x_j
$$

En estos casos no suele existir una fórmula directa sencilla para obtener todos los parámetros óptimos.

---

### 5.6.5. No linealidad en SLAM

En Pose Graph SLAM, una medición relativa puede modelarse como:

$$
\hat z_{ij}(x)
=
x_i^{-1}\oplus x_j
$$

La inversa y la composición de poses incluyen:

- senos;
- cosenos;
- productos entre variables;
- normalización angular.

Por tanto, el residuo:

$$
e_{ij}(x)
=
z_{ij}^{-1}
\oplus
\hat z_{ij}(x)
$$

es no lineal respecto a las poses.

---

### 5.6.6. No linealidad en una cámara

En una cámara pinhole:

$$
u=f_x\frac{X}{Z}+c_x
$$

$$
v=f_y\frac{Y}{Z}+c_y
$$

La división por \(Z\) hace que la proyección sea no lineal.

En Bundle Adjustment se optimizan simultáneamente:

- poses de cámara;
- posiciones de puntos 3D;
- a veces parámetros intrínsecos.

---

### 5.6.7. Ejemplo de ajuste de curva

Consideremos puntos medidos:

$$
(x_k,y_k)
$$

y un modelo no lineal:

$$
\hat y(x;a,b,c)
=
a\sin(bx+c)
$$

El vector de parámetros es:

$$
\theta=
\begin{bmatrix}
a\\
b\\
c
\end{bmatrix}
$$

Para cada punto se define el residuo:

$$
e_k(\theta)
=
y_k-\hat y(x_k;\theta)
$$

---

### 5.6.8. Función de coste del ajuste

El coste no ponderado es:

$$
F(\theta)
=
\sum_{k=1}^{m}
e_k(\theta)^2
$$

Si cada observación tiene una varianza diferente:

$$
F(\theta)
=
\sum_{k=1}^{m}
w_ke_k(\theta)^2
$$

con:

$$
w_k=\frac{1}{\sigma_k^2}
$$

La optimización busca:

$$
\theta^*
=
\arg\min_\theta
F(\theta)
$$

---

### 5.6.9. Curva inicial

Antes de optimizar se dispone de una estimación:

$$
\theta^{(0)}
$$

La curva inicial puede estar:

- desplazada;
- demasiado alta;
- demasiado baja;
- con frecuencia incorrecta;
- con fase incorrecta.

La calidad de esta estimación afecta al proceso de convergencia.

---

### 5.6.10. Iteración

Una iteración completa contiene:

```text
evaluar el modelo

calcular residuos

calcular el coste

construir una aproximación local

resolver una actualización

modificar los parámetros
```

La iteración \(t\) produce:

$$
\theta^{(t+1)}
=
\theta^{(t)}
+
\Delta\theta^{(t)}
$$

---

### 5.6.11. Superficie de coste

Si existen dos parámetros, el coste puede imaginarse como una superficie:

$$
F(\theta_1,\theta_2)
$$

Las zonas bajas representan mejores ajustes.

Las zonas altas representan errores mayores.

El optimizador intenta desplazarse desde el punto inicial hasta un valle de menor coste.

---

### 5.6.12. Gradiente

El gradiente reúne las derivadas parciales:

$$
\nabla F(\theta)
=
\begin{bmatrix}
\frac{\partial F}{\partial\theta_1}\\
\frac{\partial F}{\partial\theta_2}\\
\vdots\\
\frac{\partial F}{\partial\theta_n}
\end{bmatrix}
$$

Indica la dirección de máximo crecimiento local.

Por tanto:

$$
-\nabla F(\theta)
$$

indica una dirección local de descenso.

---

### 5.6.13. Descenso por gradiente

La actualización básica es:

$$
\theta^{(t+1)}
=
\theta^{(t)}
-
\alpha
\nabla F(\theta^{(t)})
$$

donde \(\alpha\) es la tasa de aprendizaje.

#### \(\alpha\) pequeña

- pasos seguros;
- convergencia lenta.

#### \(\alpha\) grande

- pasos rápidos;
- riesgo de oscilación;
- riesgo de divergencia.

---

### 5.6.14. Limitaciones del descenso por gradiente

El descenso por gradiente utiliza únicamente la pendiente.

No considera directamente la curvatura.

Puede ser lento cuando:

- el valle es estrecho;
- las escalas de los parámetros son muy diferentes;
- existe mala condición;
- el gradiente cambia rápidamente;
- el mínimo se encuentra en una región plana.

---

### 5.6.15. Segunda derivada y curvatura

En una dimensión, la segunda derivada es:

$$
F''(x)
$$

En varias dimensiones se utiliza la Hessiana:

$$
H(\theta)
=
\frac{\partial^2F}
{\partial\theta^2}
$$

La Hessiana describe cómo cambia la pendiente.

Puede utilizarse para adaptar la actualización a la curvatura local.

---

### 5.6.16. Método de Newton

Newton utiliza:

$$
H(\theta)
\Delta\theta
=
-\nabla F(\theta)
$$

y actualiza:

$$
\theta_{\text{nuevo}}
=
\theta+\Delta\theta
$$

En una región donde la aproximación cuadrática es buena, puede converger muy rápidamente.

Sin embargo, calcular la Hessiana exacta puede ser costoso.

---

### 5.6.17. Residuos vectoriales

En mínimos cuadrados no lineales se agrupan todos los residuos:

$$
e(\theta)
=
\begin{bmatrix}
e_1(\theta)\\
e_2(\theta)\\
\vdots\\
e_m(\theta)
\end{bmatrix}
$$

El coste es:

$$
F(\theta)
=
e(\theta)^T
\Omega
e(\theta)
$$

Si las mediciones son independientes, \(\Omega\) puede ser bloque diagonal.

---

### 5.6.18. Linealización local

Alrededor de una estimación actual \(\theta\), se aproxima:

$$
e(\theta+\Delta\theta)
\approx
e(\theta)
+
J(\theta)\Delta\theta
$$

Esta es una expansión de Taylor de primer orden.

El problema original sigue siendo no lineal, pero cada iteración resuelve una aproximación lineal local.

---

### 5.6.19. Jacobiano

El jacobiano contiene las derivadas de los residuos:

$$
J=
\frac{\partial e}{\partial\theta}
$$

Su elemento \(J_{kj}\) es:

$$
J_{kj}
=
\frac{\partial e_k}
{\partial\theta_j}
$$

Indica cuánto cambia el residuo \(e_k\) al modificar el parámetro \(\theta_j\).

---

### 5.6.20. Jacobiano del modelo sinusoidal

Para:

$$
\hat y_k
=
a\sin(bx_k+c)
$$

y:

$$
e_k=y_k-\hat y_k
$$

se obtiene:

$$
\frac{\partial e_k}{\partial a}
=
-\sin(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial b}
=
-a x_k\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial c}
=
-a\cos(bx_k+c)
$$

Cada fila del jacobiano corresponde a un punto medido.

---

### 5.6.21. Problema linealizado

Sustituyendo la aproximación:

$$
e(\theta+\Delta\theta)
\approx
e+J\Delta\theta
$$

el coste local es:

$$
F_{\mathrm{local}}(\Delta\theta)
=
(e+J\Delta\theta)^T
\Omega
(e+J\Delta\theta)
$$

Ahora el problema es cuadrático respecto a \(\Delta\theta\).

---

### 5.6.22. Gauss-Newton

Al derivar el coste linealizado se obtiene:

$$
J^T\Omega J
\Delta\theta
=
-
J^T\Omega e
$$

Se definen:

$$
H_{\mathrm{GN}}
=
J^T\Omega J
$$

$$
g=
J^T\Omega e
$$

y se resuelve:

$$
H_{\mathrm{GN}}
\Delta\theta
=
-g
$$

---

### 5.6.23. Aproximación de la Hessiana

La Hessiana exacta de un coste de mínimos cuadrados contiene dos términos:

$$
H
=
J^T\Omega J
+
\sum_k
e_k
\frac{\partial^2e_k}
{\partial\theta^2}
$$

Gauss-Newton descarta el segundo término:

$$
H\approx J^T\Omega J
$$

Esta aproximación suele funcionar bien cuando los residuos son pequeños cerca de la solución.

---

### 5.6.24. Actualización de Gauss-Newton

Cada iteración realiza:

```text
1. calcular e

2. calcular J

3. construir H = JᵀΩJ

4. construir g = JᵀΩe

5. resolver HΔθ = -g

6. actualizar θ ← θ + Δθ
```

Después se repite el proceso con la nueva estimación.

---

### 5.6.25. Levenberg-Marquardt

Levenberg-Marquardt añade amortiguación:

$$
(H+\lambda I)
\Delta\theta
=
-g
$$

Una variante utiliza:

$$
(H+\lambda\operatorname{diag}(H))
\Delta\theta
=
-g
$$

El parámetro:

$$
\lambda>0
$$

controla el tamaño y la estabilidad del paso.

---

### 5.6.26. Interpretación de \(\lambda\)

Cuando \(\lambda\) es pequeño:

```text
comportamiento parecido a Gauss-Newton
```

Cuando \(\lambda\) es grande:

```text
paso más conservador
comportamiento más cercano al descenso por gradiente
```

Levenberg-Marquardt combina rapidez cerca del mínimo y estabilidad lejos de él.

---

### 5.6.27. Paso aceptado

Después de calcular una actualización se evalúa el nuevo coste.

Si:

$$
F(\theta+\Delta\theta)
<
F(\theta)
$$

el paso puede aceptarse.

En Levenberg-Marquardt suele reducirse \(\lambda\) cuando el paso funciona.

```text
paso bueno
→ aceptar actualización
→ confiar más en el modelo local
→ disminuir damping
```

---

### 5.6.28. Paso rechazado

Si:

$$
F(\theta+\Delta\theta)
\geq
F(\theta)
$$

el paso puede rechazarse.

En ese caso se aumenta \(\lambda\) y se intenta una actualización más conservadora.

```text
paso malo
→ conservar estimación anterior
→ aumentar damping
→ calcular un paso menor
```

---

### 5.6.29. Región de confianza

Otra familia de métodos limita explícitamente el tamaño de la actualización:

$$
\lVert\Delta\theta\rVert
\leq
\Delta
$$

La aproximación local solo se considera fiable dentro de una región.

Si el modelo predice bien la reducción real, la región puede ampliarse.

Si predice mal, debe reducirse.

---

### 5.6.30. Importancia de la inicialización

Una buena inicialización puede:

- reducir el número de iteraciones;
- evitar mínimos incorrectos;
- mantener válidas las linealizaciones;
- mejorar el condicionamiento;
- evitar inversiones geométricas.

En SLAM, la odometría suele proporcionar una estimación inicial de la trayectoria.

---

### 5.6.31. Inicialización lejana

Si la estimación inicial está demasiado lejos:

- el jacobiano puede describir mal el problema;
- la actualización puede apuntar en una dirección equivocada;
- el coste puede aumentar;
- el método puede converger a otro mínimo;
- el proceso puede divergir.

La optimización no lineal no garantiza siempre encontrar el mínimo global.

---

### 5.6.32. Mínimo local

Un mínimo local cumple:

$$
F(\theta^*)
\leq
F(\theta)
$$

para puntos cercanos.

Sin embargo, puede existir otro punto más lejano con menor coste.

En funciones periódicas, como una sinusoide, pueden aparecer diferentes combinaciones de fase y frecuencia con ajustes similares.

---

### 5.6.33. Mínimo global

El mínimo global satisface:

$$
F(\theta^*)
\leq
F(\theta)
$$

para cualquier \(\theta\) del dominio.

En problemas grandes y no convexos, encontrarlo de manera garantizada puede ser muy difícil.

En SLAM se utilizan:

- buenas inicializaciones;
- cierres de ciclo validados;
- estrategias robustas;
- optimización incremental;
- métodos jerárquicos.

---

### 5.6.34. Convergencia

Se dice que el algoritmo converge cuando las estimaciones se estabilizan:

$$
\theta^{(t+1)}
\approx
\theta^{(t)}
$$

También puede comprobarse:

$$
F^{(t+1)}
\approx
F^{(t)}
$$

o:

$$
\nabla F(\theta^{(t)})
\approx0
$$

La convergencia numérica no garantiza que la solución sea físicamente correcta.

---

### 5.6.35. Criterios de parada

Un optimizador puede detenerse cuando se cumple alguno de estos criterios:

#### Cambio pequeño de parámetros

$$
\lVert\Delta\theta\rVert
<
\varepsilon_\theta
$$

#### Cambio pequeño de coste

$$
|F^{(t+1)}-F^{(t)}|
<
\varepsilon_F
$$

#### Gradiente pequeño

$$
\lVert g\rVert
<
\varepsilon_g
$$

#### Máximo de iteraciones

```text
t ≥ tmax
```

---

### 5.6.36. Coste por iteración

Una gráfica de:

$$
F^{(0)},F^{(1)},F^{(2)},\ldots
$$

permite observar el comportamiento del método.

Una secuencia típica es:

```text
reducción grande al principio

reducciones menores cerca del mínimo

estabilización final
```

La escala logarítmica puede ayudar cuando el coste disminuye varios órdenes de magnitud.

---

### 5.6.37. Oscilación

Una secuencia puede alternar entre regiones:

```text
izquierda del mínimo
derecha del mínimo
izquierda del mínimo
...
```

Puede deberse a:

- tasa de aprendizaje excesiva;
- damping insuficiente;
- mala escala;
- aproximación local deficiente.

Reducir el tamaño del paso puede estabilizarla.

---

### 5.6.38. Divergencia

Existe divergencia cuando:

- el coste crece repetidamente;
- los parámetros aumentan sin límite;
- aparecen valores no finitos;
- la curva se aleja de los datos;
- la actualización deja de ser físicamente válida.

El código debe detectar:

```text
NaN
infinito
matriz singular
coste creciente
parámetros fuera del dominio
```

---

### 5.6.39. Condicionamiento

Un sistema está mal condicionado cuando pequeñas variaciones en los datos producen cambios grandes en la solución.

Puede ocurrir si:

- dos parámetros tienen efectos casi iguales;
- las mediciones no observan alguna dirección;
- existen escalas muy diferentes;
- faltan priors;
- la geometría es degenerada.

El número de condición ayuda a detectarlo.

---

### 5.6.40. Escala de los parámetros

En un mismo problema pueden aparecer:

```text
metros
radianes
píxeles
segundos
```

Si las escalas son muy diferentes, el sistema puede estar mal equilibrado.

Las matrices de información y una parametrización adecuada ayudan a normalizar el efecto de cada componente.

---

### 5.6.41. Actualización de poses

Para parámetros euclídeos puede utilizarse:

$$
\theta_{\mathrm{nuevo}}
=
\theta+\Delta\theta
$$

Para una pose, especialmente en \(SE(2)\) o \(SE(3)\), es preferible una actualización mediante composición:

$$
x_{\mathrm{nuevo}}
=
x\oplus\Delta x
$$

o mediante una aplicación exponencial:

$$
T_{\mathrm{nuevo}}
=
\operatorname{Exp}(\Delta\xi)T
$$

---

### 5.6.42. Variedades y retractación

Las rotaciones no forman un espacio euclídeo ordinario.

Por ejemplo, sumar directamente ángulos o matrices de rotación puede producir representaciones inválidas.

Una retractación transforma un incremento local en una variable válida:

$$
x_{\mathrm{nuevo}}
=
\mathcal{R}_x(\Delta x)
$$

En \(SE(3)\), la exponencial de Lie es una elección habitual.

---

### 5.6.43. Priors dentro de la optimización

Un prior añade residuos absolutos:

$$
e_{\mathrm{prior}}(x)
$$

Durante cada iteración:

- se evalúa su residuo;
- se calcula su jacobiano;
- se añade al sistema lineal;
- se mantiene fijado el marco global.

Sin un anclaje suficiente, la Hessiana puede ser singular.

---

### 5.6.44. Errores comunes

#### Suponer que una única iteración es suficiente

La aproximación es local y debe recalcularse.

#### Confundir coste pequeño con modelo correcto

Un modelo inadecuado puede ajustar datos de forma engañosa.

#### Ignorar la inicialización

Un problema no convexo puede converger a otra solución.

#### Utilizar un paso demasiado grande

Puede aumentar el coste o provocar divergencia.

#### No comprobar el nuevo coste

Una actualización calculada no debe aceptarse automáticamente.

#### Resolver mediante inversa explícita

Es preferible resolver:

$$
H\Delta=-g
$$

sin calcular \(H^{-1}\) directamente.

#### Ignorar matrices singulares

Pueden indicar gauge, degeneración o falta de observabilidad.

#### Mezclar unidades sin ponderación

Metros y radianes necesitan escalas coherentes.

#### No normalizar ángulos

Pueden aparecer residuos discontinuos.

#### Confundir convergencia con mínimo global

El método puede detenerse en un mínimo local.

#### No guardar el historial

Sin el coste por iteración es difícil diagnosticar el comportamiento.

#### No limitar iteraciones

Un error numérico puede producir un bucle indefinido.

#### Recalcular mal el jacobiano

Debe evaluarse alrededor de la estimación actual.

#### Usar tolerancias demasiado estrictas

Puede desperdiciarse tiempo intentando mejorar cambios irrelevantes.

#### Usar tolerancias demasiado laxas

El algoritmo puede detenerse antes de obtener un ajuste adecuado.

---

### 5.6.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `06_optimizacion_iterativa.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/06_optimizacion_iterativa.py)

En este apartado no se construye un grafo de `NetworkX`. El script crea un problema de mínimos cuadrados no lineales que sirve como analogía visual de la optimización utilizada posteriormente en Graph SLAM.

El modelo ajustado es:

$$
\hat y(x;\theta)
=
a\sin(bx+c)+d
$$

con:

$$
\theta=
\begin{bmatrix}
a\\
b\\
c\\
d
\end{bmatrix}
$$

El proceso completo es:

```text
generar puntos con ruido
→ evaluar la curva inicial
→ calcular residuos
→ construir J, H y g
→ proponer una actualización amortiguada
→ aceptar o rechazar el paso
→ actualizar lambda
→ repetir hasta converger
```

Los datos deterministas y parámetros del optimizador son:

```python
    dtype=float,
)

PARAMETROS_INICIALES = np.array(
    [1.00, 1.00, 0.00, 0.70],
    dtype=float,
)

NUMERO_PUNTOS = 32
DOMINIO_X = (0.0, 6.0)
SIGMA_MEDICION = 0.10

LAMBDA_INICIAL = 1e-4
FACTOR_AUMENTO_LAMBDA = 10.0
LAMBDA_MINIMA = 1e-12
LAMBDA_MAXIMA = 1e12

MAXIMO_INTENTOS = 40
TOLERANCIA_PASO = 1e-7
TOLERANCIA_COSTE = 1e-10
TOLERANCIA_GRADIENTE = 1e-7


```

Los parámetros verdaderos son:

$$
\theta_{\mathrm{verdadera}}
=
\begin{bmatrix}
1.80\\
1.25\\
0.45\\
0.30
\end{bmatrix}
$$

La estimación inicial es:

$$
\theta^{(0)}
=
\begin{bmatrix}
1.00\\
1.00\\
0.00\\
0.70
\end{bmatrix}
$$

Se utilizan:

```text
32 puntos
dominio x ∈ [0, 6]
sigma de medición = 0.10
lambda inicial = 1e-4
máximo de intentos = 40
```

---

#### Validación de vectores

```python
def validar_vector(vector, nombre="vector", longitud=None):
    """Convierte un vector a float y valida dimensiones y valores finitos."""

    vector = np.asarray(vector, dtype=float)

    if vector.ndim != 1:
        raise ValueError(f"{nombre} debe ser un vector unidimensional.")
    if longitud is not None and vector.shape != (longitud,):
        raise ValueError(
            f"{nombre} debe contener exactamente {longitud} componentes."
        )
    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    return vector.copy()
```

La función convierte los datos a `float` y comprueba:

- que el resultado sea un vector unidimensional;
- que tenga la longitud esperada cuando se especifica;
- que no contenga valores `NaN`;
- que no contenga infinitos;
- que se devuelva una copia independiente.

---

#### Validación de parámetros

```python
def validar_parametros(parametros):
    """Valida los parámetros (amplitud, frecuencia, fase, desplazamiento)."""

    parametros = validar_vector(
        parametros,
        "parámetros",
        longitud=4,
    )

    amplitud, frecuencia, fase, desplazamiento = parametros

    if amplitud <= 0.0:
        raise ValueError("La amplitud debe ser positiva.")
    if frecuencia <= 0.0:
        raise ValueError("La frecuencia debe ser positiva.")
    if not np.isfinite(fase) or not np.isfinite(desplazamiento):
        raise ValueError("La fase y el desplazamiento deben ser finitos.")

    return parametros
```

Los cuatro parámetros representan:

```text
a:
amplitud

b:
frecuencia

c:
fase

d:
desplazamiento vertical
```

La amplitud y la frecuencia deben ser estrictamente positivas. La fase y el desplazamiento deben ser finitos.

---

#### Evaluación del modelo no lineal

```python
def evaluar_modelo(x, parametros):
    """Evalúa y = a sin(bx + c) + d."""

    x = validar_vector(x, "x")
    amplitud, frecuencia, fase, desplazamiento = validar_parametros(parametros)

    return (
        amplitud * np.sin(frecuencia * x + fase)
        + desplazamiento
    )
```

El modelo es:

$$
\hat y_k
=
a\sin(bx_k+c)+d
$$

La dependencia respecto a $b$ y $c$ es no lineal, por lo que no puede resolverse mediante una única ecuación lineal global.

---

#### Generación de puntos con ruido

```python
def generar_datos_ruidosos(
    numero_puntos=NUMERO_PUNTOS,
    dominio=DOMINIO_X,
    parametros_verdaderos=PARAMETROS_VERDADEROS,
):
    """Genera puntos reproducibles mediante una combinación determinista de ondas."""

    numero_puntos = int(numero_puntos)

    if numero_puntos < 8:
        raise ValueError("Se necesitan al menos ocho puntos.")
    if len(dominio) != 2:
        raise ValueError("El dominio debe contener un límite inferior y otro superior.")

    x_min, x_max = map(float, dominio)

    if not np.isfinite(x_min) or not np.isfinite(x_max) or x_min >= x_max:
        raise ValueError("El dominio debe ser finito y creciente.")

    x = np.linspace(x_min, x_max, numero_puntos, dtype=float)
    curva_verdadera = evaluar_modelo(x, parametros_verdaderos)

    ruido = (
        0.090 * np.sin(2.70 * x)
        + 0.045 * np.cos(5.10 * x)
        + 0.020 * np.sin(8.30 * x)
    )

    y = curva_verdadera + ruido
    sigmas = np.full(numero_puntos, SIGMA_MEDICION, dtype=float)

    return {
        "x": x,
        "y": y,
        "true_curve": curva_verdadera,
        "noise": ruido,
        "sigmas": sigmas,
    }
```

Los puntos se generan de forma reproducible.

La curva verdadera se evalúa con los parámetros conocidos y después se añade:

$$
n(x)
=
0.090\sin(2.70x)
+
0.045\cos(5.10x)
+
0.020\sin(8.30x)
$$

Por tanto:

$$
y_k
=
\hat y(x_k;\theta_{\mathrm{verdadera}})
+
n(x_k)
$$

El ruido no utiliza números aleatorios. Así, todas las ejecuciones producen exactamente los mismos puntos y resultados.

La función devuelve:

```text
x
y medido
curva verdadera
ruido añadido
desviaciones estándar
```

---

#### Cálculo de residuos

```python
def calcular_residuos(x, y, parametros):
    """Calcula e = y_medido - y_predicho."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")

    if x.shape != y.shape:
        raise ValueError("x e y deben tener la misma longitud.")

    return y - evaluar_modelo(x, parametros)
```

El residuo de cada punto es:

$$
e_k
=
y_k-\hat y(x_k;\theta)
$$

Un residuo positivo indica que el punto medido se encuentra por encima de la curva predicha.

Un residuo negativo indica que se encuentra por debajo.

---

#### Cálculo de pesos

```python
def calcular_pesos(sigmas):
    """Calcula pesos escalares inversamente proporcionales a la varianza."""

    sigmas = validar_vector(sigmas, "sigmas")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return 1.0 / (sigmas**2)
```

Cada observación recibe:

$$
w_k
=
\frac{1}{\sigma_k^2}
$$

Como todas las desviaciones estándar son:

$$
\sigma_k=0.10
$$

los pesos utilizados son:

$$
w_k=100
$$

---

#### Función de coste

```python
def calcular_coste(residuos, pesos):
    """Calcula 1/2 sum_k w_k e_k²."""

    residuos = validar_vector(residuos, "residuos")
    pesos = validar_vector(pesos, "pesos")

    if residuos.shape != pesos.shape:
        raise ValueError("Los residuos y los pesos deben tener la misma longitud.")
    if np.any(pesos <= 0.0):
        raise ValueError("Los pesos deben ser positivos.")

    coste = 0.5 * float(np.sum(pesos * residuos**2))

    if coste < -1e-12:
        raise ValueError("El coste no puede ser negativo.")

    return max(coste, 0.0)
```

El script utiliza el coste:

$$
F(\theta)
=
\frac{1}{2}
\sum_k
w_ke_k^2
$$

El factor \(1/2\) simplifica las derivadas y no cambia la posición del mínimo.

Los costes principales son:


```text
coste inicial:
2753.255409952

coste final:
6.925793850

reducción:
2746.329616102
```

---

#### Jacobiano analítico

```python
def calcular_jacobiano_analitico(x, parametros):
    """Calcula el jacobiano de e = y - [a sin(bx+c) + d]."""

    x = validar_vector(x, "x")
    amplitud, frecuencia, fase, _ = validar_parametros(parametros)

    argumento = frecuencia * x + fase
    seno = np.sin(argumento)
    coseno = np.cos(argumento)

    return np.column_stack(
        [
            -seno,
            -amplitud * x * coseno,
            -amplitud * coseno,
            -np.ones_like(x),
        ]
    )
```

Para:

$$
e_k
=
y_k-
\left[
a\sin(bx_k+c)+d
\right]
$$

las derivadas son:

$$
\frac{\partial e_k}{\partial a}
=
-\sin(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial b}
=
-ax_k\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial c}
=
-a\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial d}
=
-1
$$

Cada fila del jacobiano corresponde a un punto y cada columna a un parámetro.

Con 32 puntos y cuatro parámetros:

$$
J\in\mathbb{R}^{32\times4}
$$

---

#### Jacobiano numérico

```python
def calcular_jacobiano_numerico(x, y, parametros, epsilon=1e-7):
    """Aproxima el jacobiano de los residuos mediante diferencias centrales."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")
    parametros = validar_parametros(parametros)
    epsilon = float(epsilon)

    if x.shape != y.shape:
        raise ValueError("x e y deben tener la misma longitud.")
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    jacobiano = np.zeros((x.size, parametros.size), dtype=float)

    for columna in range(parametros.size):
        positivos = parametros.copy()
        negativos = parametros.copy()
        positivos[columna] += epsilon
        negativos[columna] -= epsilon

        if columna in {0, 1} and negativos[columna] <= 0.0:
            raise ValueError(
                "epsilon es demasiado grande para amplitud o frecuencia."
            )

        residuos_positivos = calcular_residuos(x, y, positivos)
        residuos_negativos = calcular_residuos(x, y, negativos)

        jacobiano[:, columna] = (
            residuos_positivos - residuos_negativos
        ) / (2.0 * epsilon)

    return jacobiano
```

La derivada numérica utiliza diferencias centrales:

$$
J_{:,j}
\approx
\frac{
e(\theta+\varepsilon u_j)
-
e(\theta-\varepsilon u_j)
}{
2\varepsilon
}
$$

con:

```text
epsilon = 1e-7
```

Esta versión no se usa como jacobiano principal del optimizador. Se utiliza para comprobar que la expresión analítica es correcta.

---

#### Validación del jacobiano

```python
def validar_jacobiano(
    x,
    y,
    parametros,
    tolerancia_absoluta=2e-6,
    tolerancia_relativa=2e-6,
):
    """Compara el jacobiano analítico con uno calculado numéricamente."""

    analitico = calcular_jacobiano_analitico(x, parametros)
    numerico = calcular_jacobiano_numerico(x, y, parametros)

    error_maximo = float(np.max(np.abs(analitico - numerico)))

    if not np.allclose(
        analitico,
        numerico,
        atol=tolerancia_absoluta,
        rtol=tolerancia_relativa,
    ):
        raise ValueError(
            "El jacobiano analítico no coincide con el jacobiano numérico."
        )

    return error_maximo
```

La función compara:

```text
jacobiano analítico
jacobiano numérico
```

y exige coincidencia dentro de tolerancias absolutas y relativas.

La comprobación se realiza tanto con los parámetros iniciales como con los parámetros finales.

---

#### Construcción del sistema de Gauss-Newton

```python
def construir_sistema_gauss_newton(
    x,
    y,
    parametros,
    pesos,
):
    """Construye H = JᵀWJ y g = JᵀWe."""

    residuos = calcular_residuos(x, y, parametros)
    pesos = validar_vector(pesos, "pesos")

    if pesos.shape != residuos.shape:
        raise ValueError("Los pesos no coinciden con el número de residuos.")

    jacobiano = calcular_jacobiano_analitico(x, parametros)
    raiz_pesos = np.sqrt(pesos)

    jacobiano_ponderado = jacobiano * raiz_pesos[:, None]
    residuos_ponderados = residuos * raiz_pesos

    hessiana = jacobiano_ponderado.T @ jacobiano_ponderado
    gradiente = jacobiano_ponderado.T @ residuos_ponderados

    if not np.allclose(hessiana, hessiana.T, atol=1e-10):
        raise ValueError("La Hessiana aproximada debe ser simétrica.")

    singulares = np.linalg.svd(hessiana, compute_uv=False)
    positivos = singulares[singulares > 1e-14]
    condicion = (
        float(positivos[0] / positivos[-1])
        if positivos.size
        else float("inf")
    )

    return {
        "residuals": residuos,
        "jacobian": jacobiano,
        "weighted_jacobian": jacobiano_ponderado,
        "weighted_residuals": residuos_ponderados,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": calcular_coste(residuos, pesos),
        "gradient_norm": float(np.linalg.norm(gradiente)),
        "condition_number": condicion,
    }
```

Primero se ponderan los residuos y el jacobiano:

$$
J_w=W^{1/2}J
$$

$$
e_w=W^{1/2}e
$$

Después se construyen:

$$
H
=
J_w^TJ_w
=
J^TWJ
$$

$$
g
=
J_w^Te_w
=
J^TWe
$$

La función devuelve:

```text
residuos
jacobiano
jacobiano ponderado
residuos ponderados
Hessiana aproximada
gradiente
coste
norma del gradiente
número de condición
```

La Hessiana aproximada debe ser simétrica:

$$
H=H^T
$$

El número de condición permite detectar sistemas numéricamente delicados.

---

#### Resolución de la actualización amortiguada

```python
def resolver_actualizacion(
    hessiana,
    gradiente,
    amortiguacion,
):
    """Resuelve (H + lambda diag(H)) delta = -g sin invertir matrices."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = validar_vector(gradiente, "gradiente")
    amortiguacion = float(amortiguacion)

    if hessiana.shape != (gradiente.size, gradiente.size):
        raise ValueError("H y g tienen dimensiones incompatibles.")
    if not np.all(np.isfinite(hessiana)):
        raise ValueError("La Hessiana debe contener valores finitos.")
    if not np.isfinite(amortiguacion) or amortiguacion <= 0.0:
        raise ValueError("La amortiguación debe ser positiva y finita.")

    diagonal = np.maximum(np.diag(hessiana), 1e-12)
    sistema = hessiana + amortiguacion * np.diag(diagonal)

    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError as exc:
        raise ValueError("No se pudo resolver el sistema amortiguado.") from exc

    if not np.all(np.isfinite(incremento)):
        raise ValueError("La actualización contiene valores no finitos.")

    return {
        "delta": incremento,
        "damped_hessian": sistema,
        "diagonal": diagonal,
    }
```

Levenberg-Marquardt resuelve:

$$
\left(
H+\lambda\operatorname{diag}(H)
\right)
\Delta\theta
=
-g
$$

La implementación utiliza:

```python
np.linalg.solve(...)
```

y no calcula la inversa explícita de la matriz.

El término diagonal se limita inferiormente para evitar amortiguaciones nulas en componentes degeneradas.

---

#### Aplicación de la actualización

```python
def aplicar_actualizacion(parametros, incremento):
    """Suma un incremento y valida el nuevo vector de parámetros."""

    parametros = validar_parametros(parametros)
    incremento = validar_vector(
        incremento,
        "incremento",
        longitud=parametros.size,
    )

    candidato = parametros + incremento

    if candidato[0] <= 0.0 or candidato[1] <= 0.0:
        return None

    return validar_parametros(candidato)
```

La propuesta es:

$$
\theta_{\mathrm{candidata}}
=
\theta+\Delta\theta
$$

Si la amplitud o la frecuencia dejan de ser positivas, la propuesta se considera inválida y se rechaza.

---

#### Reducción predicha

```python
def calcular_reduccion_predicha(
    gradiente,
    hessiana,
    incremento,
):
    """Calcula la reducción del modelo cuadrático de Gauss-Newton."""

    gradiente = validar_vector(gradiente, "gradiente")
    incremento = validar_vector(
        incremento,
        "incremento",
        longitud=gradiente.size,
    )
    hessiana = np.asarray(hessiana, dtype=float)

    reduccion = -float(
        gradiente @ incremento
        + 0.5 * incremento @ hessiana @ incremento
    )

    return reduccion
```

El modelo cuadrático local predice una reducción:

$$
\Delta F_{\mathrm{pred}}
=
-
\left(
g^T\Delta\theta
+
\frac{1}{2}
\Delta\theta^TH\Delta\theta
\right)
$$

Esta cantidad se compara con la reducción real:

$$
\Delta F_{\mathrm{real}}
=
F(\theta)
-
F(\theta+\Delta\theta)
$$

---

#### Actualización del damping

```python
def actualizar_amortiguacion(
    amortiguacion,
    rho,
    aceptado,
):
    """Actualiza lambda: disminuye tras un buen paso y aumenta tras un rechazo."""

    amortiguacion = float(amortiguacion)
    rho = float(rho)

    if aceptado:
        factor = min(
            1.0,
            max(
                1.0 / 3.0,
                1.0 - (2.0 * rho - 1.0) ** 3,
            ),
        )
        nueva = amortiguacion * factor
    else:
        nueva = amortiguacion * FACTOR_AUMENTO_LAMBDA

    return float(np.clip(nueva, LAMBDA_MINIMA, LAMBDA_MAXIMA))
```

Se define:

$$
\rho
=
\frac{
\Delta F_{\mathrm{real}}
}{
\Delta F_{\mathrm{pred}}
}
$$

Si el paso es aceptado, \(\lambda\) disminuye o se mantiene.

Si el paso es rechazado:

$$
\lambda_{\mathrm{nueva}}
=
10\lambda
$$

El damping queda limitado al intervalo:

$$
10^{-12}
\leq
\lambda
\leq
10^{12}
$$

---

#### Criterios de convergencia

```python
def comprobar_convergencia(
    coste_anterior,
    coste_nuevo,
    norma_incremento,
    norma_gradiente,
):
    """Evalúa tres criterios de parada independientes."""

    cambio_coste = abs(float(coste_anterior) - float(coste_nuevo))

    return {
        "step": norma_incremento < TOLERANCIA_PASO,
        "cost": cambio_coste < TOLERANCIA_COSTE,
        "gradient": norma_gradiente < TOLERANCIA_GRADIENTE,
        "converged": (
            norma_incremento < TOLERANCIA_PASO
            or cambio_coste < TOLERANCIA_COSTE
            or norma_gradiente < TOLERANCIA_GRADIENTE
        ),
        "cost_change": cambio_coste,
    }
```

El algoritmo puede detenerse por cualquiera de estos criterios:

#### Paso pequeño

$$
\lVert\Delta\theta\rVert
<
10^{-7}
$$

#### Cambio de coste pequeño

$$
|F_{\mathrm{anterior}}-F_{\mathrm{nuevo}}|
<
10^{-10}
$$

#### Gradiente pequeño

$$
\lVert g\rVert
<
10^{-7}
$$

La función devuelve cada criterio por separado y una marca conjunta de convergencia.

---

#### Optimización completa con Levenberg-Marquardt

```python
def ejecutar_levenberg_marquardt(
    x,
    y,
    sigmas,
    parametros_iniciales=PARAMETROS_INICIALES,
    lambda_inicial=LAMBDA_INICIAL,
    maximo_intentos=MAXIMO_INTENTOS,
):
    """Ajusta la curva y conserva cada propuesta aceptada o rechazada."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")
    sigmas = validar_vector(sigmas, "sigmas")
    parametros = validar_parametros(parametros_iniciales)

    if x.shape != y.shape or x.shape != sigmas.shape:
        raise ValueError("x, y y sigmas deben tener la misma longitud.")

    pesos = calcular_pesos(sigmas)
    amortiguacion = float(lambda_inicial)
    historial = []
    costes_aceptados = []

    sistema_inicial = construir_sistema_gauss_newton(
        x,
        y,
        parametros,
        pesos,
    )
    costes_aceptados.append(sistema_inicial["cost"])

    convergencia = {
        "converged": False,
        "step": False,
        "cost": False,
        "gradient": False,
        "cost_change": float("inf"),
    }

    for intento in range(int(maximo_intentos)):
        sistema = construir_sistema_gauss_newton(
            x,
            y,
            parametros,
            pesos,
        )
        solucion = resolver_actualizacion(
            sistema["hessian"],
            sistema["gradient"],
            amortiguacion,
        )

        incremento = solucion["delta"]
        norma_incremento = float(np.linalg.norm(incremento))
        candidato = aplicar_actualizacion(parametros, incremento)

        coste_actual = sistema["cost"]
        coste_candidato = float("inf")

        if candidato is not None:
            residuos_candidato = calcular_residuos(x, y, candidato)
            coste_candidato = calcular_coste(
                residuos_candidato,
                pesos,
            )

        reduccion_real = coste_actual - coste_candidato
        reduccion_predicha = calcular_reduccion_predicha(
            sistema["gradient"],
            sistema["hessian"],
            incremento,
        )

        rho = (
            reduccion_real / reduccion_predicha
            if reduccion_predicha > 0.0
            else float("-inf")
        )

        aceptado = bool(
            candidato is not None
            and np.isfinite(coste_candidato)
            and reduccion_real > 0.0
            and rho > 1e-4
        )

        lambda_siguiente = actualizar_amortiguacion(
            amortiguacion,
            rho,
            aceptado,
        )

        registro = {
            "trial": intento,
            "accepted": aceptado,
            "parameters": parametros.copy(),
            "candidate_parameters": (
                candidato.copy()
                if candidato is not None
                else None
            ),
            "cost": coste_actual,
            "candidate_cost": coste_candidato,
            "lambda": amortiguacion,
            "next_lambda": lambda_siguiente,
            "delta": incremento.copy(),
            "step_norm": norma_incremento,
            "gradient_norm": sistema["gradient_norm"],
            "condition_number": sistema["condition_number"],
            "predicted_reduction": reduccion_predicha,
            "actual_reduction": reduccion_real,
            "rho": rho,
        }

        if aceptado:
            convergencia = comprobar_convergencia(
                coste_actual,
                coste_candidato,
                norma_incremento,
                sistema["gradient_norm"],
            )
            parametros = candidato
            costes_aceptados.append(coste_candidato)
        else:
            convergencia = {
                "converged": False,
                "step": False,
                "cost": False,
                "gradient": False,
                "cost_change": 0.0,
            }

        registro["convergence"] = dict(convergencia)
        historial.append(registro)
        amortiguacion = lambda_siguiente

        if aceptado and convergencia["converged"]:
            break

    sistema_final = construir_sistema_gauss_newton(
        x,
        y,
        parametros,
        pesos,
    )

    return {
        "initial_parameters": validar_parametros(parametros_iniciales),
        "final_parameters": parametros,
        "weights": pesos,
        "history": historial,
        "accepted_costs": np.asarray(costes_aceptados, dtype=float),
        "initial_cost": float(costes_aceptados[0]),
        "final_cost": sistema_final["cost"],
        "final_residuals": sistema_final["residuals"],
        "final_jacobian": sistema_final["jacobian"],
        "final_hessian": sistema_final["hessian"],
        "final_gradient": sistema_final["gradient"],
        "final_gradient_norm": sistema_final["gradient_norm"],
        "final_condition_number": sistema_final["condition_number"],
        "final_lambda": amortiguacion,
        "convergence": convergencia,
    }
```

Esta función contiene el bucle iterativo principal.

En cada intento:

1. calcula \(e\), \(J\), \(H\) y \(g\);
2. resuelve la actualización amortiguada;
3. construye los parámetros candidatos;
4. calcula el coste candidato;
5. calcula la reducción real;
6. calcula la reducción predicha;
7. obtiene \(\rho\);
8. acepta o rechaza el paso;
9. actualiza \(\lambda\);
10. registra todas las magnitudes;
11. comprueba la convergencia.

Un paso se acepta cuando:

```text
el candidato es válido
el coste candidato es finito
la reducción real es positiva
rho > 1e-4
```

Cada registro conserva:

```text
número de intento
aceptación o rechazo
parámetros actuales
parámetros candidatos
coste actual
coste candidato
lambda actual
lambda siguiente
incremento
norma del paso
norma del gradiente
número de condición
reducción predicha
reducción real
rho
criterios de convergencia
```

La ejecución produce:


```text
intentos totales:
15

pasos aceptados:
11

pasos rechazados:
4

coste inicial:
2753.255409952

coste final:
6.925793850

lambda final:
5.80786899943e-05
```

Un paso rechazado representativo es:


```text
intento:
1

coste actual:
1459.785488793

coste candidato:
2525.562656312

lambda:
0.0001

lambda siguiente:
0.001

rho:
-0.735235463

resultado:
rechazado
```

Un paso aceptado representativo es:


```text
intento:
0

coste actual:
2753.255409952

coste candidato:
1459.785488793

lambda:
0.0001

lambda siguiente:
0.0001

rho:
0.491185408

resultado:
aceptado
```

---

#### Métricas del ajuste

```python
def calcular_metricas_ajuste(
    x,
    y,
    parametros,
    parametros_verdaderos,
):
    """Calcula RMSE, error máximo y distancia a los parámetros verdaderos."""

    residuos = calcular_residuos(x, y, parametros)
    parametros = validar_parametros(parametros)
    parametros_verdaderos = validar_parametros(parametros_verdaderos)

    return {
        "rmse": float(np.sqrt(np.mean(residuos**2))),
        "mae": float(np.mean(np.abs(residuos))),
        "max_abs_error": float(np.max(np.abs(residuos))),
        "parameter_error": float(
            np.linalg.norm(parametros - parametros_verdaderos)
        ),
    }
```

La función calcula:

#### RMSE

$$
\operatorname{RMSE}
=
\sqrt{
\frac{1}{m}
\sum_k e_k^2
}
$$

#### MAE

$$
\operatorname{MAE}
=
\frac{1}{m}
\sum_k |e_k|
$$

#### Error máximo

$$
e_{\max}
=
\max_k |e_k|
$$

#### Error de parámetros

$$
e_\theta
=
\left\lVert
\theta-\theta_{\mathrm{verdadera}}
\right\rVert_2
$$

Los resultados son:

| Métrica | Inicial | Final |
|---|---:|---:|
| RMSE | `1.311786809` | `0.065792258` |
| MAE | `1.152179779` | `0.055155711` |
| Error máximo | `2.064035002` | `0.139887670` |
| Error de parámetros | `1.031988372` | `0.039155167` |

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    data,
    optimization,
    visible_points=None,
    current_parameters=None,
    candidate_parameters=None,
    visible_history_count=0,
    show_true_curve=False,
    show_initial_curve=False,
    show_current_curve=False,
    show_candidate_curve=False,
    show_final_curve=False,
    show_residuals=False,
    show_cost_history=False,
    show_linearization=False,
    show_damping=False,
    show_connections=False,
    accepted=None,
    trial=None,
):
    """Crea un fotograma independiente con todos los datos necesarios."""

    if visible_points is None:
        visible_points = data["x"].size
    if current_parameters is None:
        current_parameters = optimization["initial_parameters"]

    current_parameters = validar_parametros(current_parameters)
    candidate_curve = None

    if candidate_parameters is not None:
        candidate_parameters = validar_parametros(candidate_parameters)
        candidate_curve = evaluar_modelo(
            data["x"],
            candidate_parameters,
        )

    current_curve = evaluar_modelo(
        data["x"],
        current_parameters,
    )

    current_residuals = data["y"] - current_curve
    current_cost = calcular_coste(
        current_residuals,
        optimization["weights"],
    )

    record = None
    if trial is not None and 0 <= trial < len(optimization["history"]):
        record = optimization["history"][trial]

    return {
        "phase": phase,
        "message": message,
        "x_values": _serializar_vector(data["x"]),
        "y_values": _serializar_vector(data["y"]),
        "true_curve": _serializar_vector(data["true_curve"]),
        "initial_curve": _serializar_vector(
            evaluar_modelo(
                data["x"],
                optimization["initial_parameters"],
            )
        ),
        "current_curve": _serializar_vector(current_curve),
        "candidate_curve": (
            _serializar_vector(candidate_curve)
            if candidate_curve is not None
            else None
        ),
        "final_curve": _serializar_vector(
            evaluar_modelo(
                data["x"],
                optimization["final_parameters"],
            )
        ),
        "true_parameters": _serializar_vector(PARAMETROS_VERDADEROS),
        "initial_parameters": _serializar_vector(
            optimization["initial_parameters"]
        ),
        "current_parameters": _serializar_vector(current_parameters),
        "candidate_parameters": (
            _serializar_vector(candidate_parameters)
            if candidate_parameters is not None
            else None
        ),
        "final_parameters": _serializar_vector(
            optimization["final_parameters"]
        ),
        "current_residuals": _serializar_vector(current_residuals),
        "initial_cost": float(optimization["initial_cost"]),
        "current_cost": float(current_cost),
        "final_cost": float(optimization["final_cost"]),
        "accepted_costs": _serializar_vector(
            optimization["accepted_costs"]
        ),
        "history": _serializar_historial(optimization["history"]),
        "visible_history_count": int(visible_history_count),
        "visible_points": int(visible_points),
        "show_true_curve": bool(show_true_curve),
        "show_initial_curve": bool(show_initial_curve),
        "show_current_curve": bool(show_current_curve),
        "show_candidate_curve": bool(show_candidate_curve),
        "show_final_curve": bool(show_final_curve),
        "show_residuals": bool(show_residuals),
        "show_cost_history": bool(show_cost_history),
        "show_linearization": bool(show_linearization),
        "show_damping": bool(show_damping),
        "show_connections": bool(show_connections),
        "accepted": accepted,
        "trial": trial,
        "lambda": (
            float(record["lambda"])
            if record is not None
            else float(LAMBDA_INICIAL)
        ),
        "next_lambda": (
            float(record["next_lambda"])
            if record is not None
            else float(LAMBDA_INICIAL)
        ),
        "step_norm": (
            float(record["step_norm"])
            if record is not None
            else 0.0
        ),
        "gradient_norm": (
            float(record["gradient_norm"])
            if record is not None
            else 0.0
        ),
        "condition_number": (
            float(record["condition_number"])
            if record is not None
            else 0.0
        ),
        "rho": (
            float(record["rho"])
            if record is not None
            else 0.0
        ),
        "candidate_cost": (
            float(record["candidate_cost"])
            if record is not None
            else float(current_cost)
        ),
        "actual_reduction": (
            float(record["actual_reduction"])
            if record is not None
            else 0.0
        ),
        "predicted_reduction": (
            float(record["predicted_reduction"])
            if record is not None
            else 0.0
        ),
        "final_metrics": calcular_metricas_ajuste(
            data["x"],
            data["y"],
            optimization["final_parameters"],
            PARAMETROS_VERDADEROS,
        ),
        "initial_metrics": calcular_metricas_ajuste(
            data["x"],
            data["y"],
            optimization["initial_parameters"],
            PARAMETROS_VERDADEROS,
        ),
    }
```

El script principal prepara estados independientes con:

```text
puntos visibles
curva verdadera
curva inicial
curva actual
curva candidata
curva final
residuos
historial de costes
lambda
norma del paso
norma del gradiente
número de condición
rho
reducción real y predicha
métricas iniciales y finales
```

Esta función únicamente organiza los resultados calculados. No contiene el código encargado de dibujarlos.

---

#### Secuencia completa de estados

```python
def crear_estados_animacion(data, optimization):
    """Crea una secuencia didáctica completa para el apartado 5.6."""

    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    data=data,
                    optimization=optimization,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Los modelos no lineales se ajustan mediante aproximaciones locales sucesivas.",
        repeat=3,
        visible_points=0,
    )

    add(
        "true_model",
        "La curva verdadera solo se utiliza para generar y validar el ejemplo.",
        repeat=3,
        visible_points=0,
        show_true_curve=True,
    )

    for count in [4, 8, 12, 18, 24, data["x"].size]:
        add(
            "measurements",
            "Se incorporan mediciones con ruido determinista.",
            visible_points=count,
            show_true_curve=True,
        )

    add(
        "initial_curve",
        "La estimación inicial no explica correctamente los puntos medidos.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
    )

    add(
        "initial_residuals",
        "Los segmentos verticales representan los residuos de la estimación actual.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_residuals=True,
        show_cost_history=True,
    )

    add(
        "linearization",
        "Se linealizan los residuos y se construyen J, H=JᵀWJ y g=JᵀWe.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
    )

    current_parameters = optimization["initial_parameters"].copy()
    visible_history = 0

    for trial, record in enumerate(optimization["history"]):
        candidate = record["candidate_parameters"]

        add(
            "proposal",
            "Levenberg-Marquardt propone una actualización amortiguada.",
            current_parameters=current_parameters,
            candidate_parameters=candidate,
            visible_history_count=visible_history,
            show_true_curve=True,
            show_initial_curve=True,
            show_current_curve=True,
            show_candidate_curve=candidate is not None,
            show_residuals=True,
            show_cost_history=True,
            show_linearization=True,
            show_damping=True,
            accepted=None,
            trial=trial,
        )

        visible_history = trial + 1

        if record["accepted"]:
            add(
                "accepted",
                "El coste disminuye: el paso se acepta y lambda se reduce.",
                current_parameters=current_parameters,
                candidate_parameters=candidate,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_candidate_curve=True,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=True,
                trial=trial,
            )

            current_parameters = candidate.copy()

            add(
                "updated",
                "La curva aceptada se convierte en la nueva estimación.",
                current_parameters=current_parameters,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=True,
                trial=trial,
            )
        else:
            add(
                "rejected",
                "El coste aumentaría: el paso se rechaza y lambda se incrementa.",
                repeat=2,
                current_parameters=current_parameters,
                candidate_parameters=candidate,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_candidate_curve=candidate is not None,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=False,
                trial=trial,
            )

    add(
        "convergence",
        "Las actualizaciones ya son pequeñas y el coste se ha estabilizado.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    add(
        "connections",
        "La misma estructura iterativa aparece en Gauss-Newton, LM y Graph SLAM.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        show_connections=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    add(
        "summary",
        "Linealizar, resolver, actualizar y repetir transforma el ajuste no lineal.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        show_connections=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    for index, state in enumerate(states, start=1):
        state["step"] = index
        state["total_steps"] = len(states)

    return states
```

La secuencia didáctica muestra:

1. introducción al problema no lineal;
2. curva verdadera;
3. aparición progresiva de los puntos;
4. curva inicial;
5. residuos iniciales;
6. linealización;
7. propuesta de cada actualización;
8. aceptación de pasos útiles;
9. rechazo de pasos perjudiciales;
10. actualización del damping;
11. convergencia;
12. conexión con Gauss-Newton, Levenberg-Marquardt y Graph SLAM;
13. resumen final.

El resultado contiene:


```text
78 estados
```

---

#### Validación del descenso del coste

```python
def validar_descenso_coste(optimization):
    """Comprueba que los costes aceptados sean monótonos no crecientes."""

    accepted_costs = validar_vector(
        optimization["accepted_costs"],
        "costes aceptados",
    )

    if accepted_costs.size < 2:
        raise ValueError("Debe existir al menos una actualización aceptada.")

    differences = np.diff(accepted_costs)

    if np.any(differences > 1e-9):
        raise ValueError("Un paso aceptado aumentó el coste.")

    return differences
```

Los costes de los pasos aceptados deben cumplir:

$$
F^{(t+1)}
\leq
F^{(t)}
$$

Los candidatos rechazados pueden tener un coste mayor, pero nunca sustituyen a la estimación actual.

---

#### Validación completa

```python
def validar_resultados(data, optimization, states):
    """Ejecuta comprobaciones matemáticas, numéricas y didácticas."""

    x = validar_vector(data["x"], "x")
    y = validar_vector(data["y"], "y")
    sigmas = validar_vector(data["sigmas"], "sigmas")

    if x.shape != y.shape or x.shape != sigmas.shape:
        raise ValueError("Los datos del ejemplo no tienen dimensiones coherentes.")

    validar_jacobiano(
        x,
        y,
        optimization["initial_parameters"],
    )
    validar_jacobiano(
        x,
        y,
        optimization["final_parameters"],
    )

    validar_descenso_coste(optimization)

    if optimization["final_cost"] >= optimization["initial_cost"]:
        raise ValueError("El coste final debe ser menor que el coste inicial.")

    if not np.all(np.isfinite(optimization["final_parameters"])):
        raise ValueError("Los parámetros finales deben ser finitos.")

    initial_metrics = calcular_metricas_ajuste(
        x,
        y,
        optimization["initial_parameters"],
        PARAMETROS_VERDADEROS,
    )
    final_metrics = calcular_metricas_ajuste(
        x,
        y,
        optimization["final_parameters"],
        PARAMETROS_VERDADEROS,
    )

    if final_metrics["rmse"] >= initial_metrics["rmse"]:
        raise ValueError("El RMSE final debe ser menor que el inicial.")
    if final_metrics["parameter_error"] >= initial_metrics["parameter_error"]:
        raise ValueError(
            "Los parámetros finales deben acercarse a los parámetros verdaderos."
        )

    rejected = [
        record
        for record in optimization["history"]
        if not record["accepted"]
    ]
    accepted = [
        record
        for record in optimization["history"]
        if record["accepted"]
    ]

    if not rejected:
        raise ValueError(
            "La demostración debe contener al menos un paso rechazado."
        )
    if not accepted:
        raise ValueError(
            "La demostración debe contener al menos un paso aceptado."
        )

    for record in rejected:
        if record["next_lambda"] <= record["lambda"]:
            raise ValueError("lambda debe aumentar tras un rechazo.")

    for record in accepted:
        if record["next_lambda"] > record["lambda"] * 1.000001:
            raise ValueError("lambda no debe aumentar tras un paso aceptado.")

    if len(states) < 60:
        raise ValueError("La demostración debe contener al menos sesenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if not states[-1].get("show_final_curve"):
        raise ValueError("La imagen final debe mostrar la curva ajustada.")
    if not states[-1].get("show_cost_history"):
        raise ValueError("La imagen final debe mostrar el historial de coste.")

    return {
        "initial_metrics": initial_metrics,
        "final_metrics": final_metrics,
        "accepted_steps": len(accepted),
        "rejected_steps": len(rejected),
    }
```

La validación comprueba:

- coherencia de dimensiones;
- valores finitos;
- jacobiano analítico frente al numérico;
- descenso monótono de los costes aceptados;
- coste final menor que el inicial;
- parámetros finales finitos;
- RMSE final menor;
- parámetros más próximos a los verdaderos;
- existencia de pasos aceptados;
- existencia de pasos rechazados;
- aumento de \(\lambda\) después de un rechazo;
- no aumento de \(\lambda\) después de un paso aceptado;
- al menos sesenta estados;
- presencia de la curva final;
- presencia del historial de coste.

Los parámetros obtenidos son:


$$
\theta_{\mathrm{final}}
=
\begin{bmatrix}
1.808920\\
1.241056\\
0.484508\\
0.313520
\end{bmatrix}
$$

La comparación completa es:

| Parámetro | Verdadero | Inicial | Final |
|---|---:|---:|---:|
| $a$ | `1.800000` | `1.000000` | `1.808920` |
| $b$ | `1.250000` | `1.000000` | `1.241056` |
| $c$ | `0.450000` | `0.000000` | `0.484508` |
| $d$ | `0.300000` | `0.700000` | `0.313520` |

La idea central del código es:

```text
un problema no lineal
se resuelve mediante aproximaciones locales

cada intento propone una curva candidata

los pasos que reducen el coste se aceptan

los pasos perjudiciales se rechazan

el damping regula la confianza
en la aproximación de Gauss-Newton
```

---

### 5.6.46. Resultado visual

![Optimización no lineal iterativa](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/06_optimizacion_iterativa.png)

La imagen final resume todo el ajuste no lineal.

En el panel principal aparecen:

- los 32 puntos con ruido;
- la curva verdadera utilizada para generar el ejemplo;
- la curva inicial;
- la curva final ajustada;
- los residuos finales;
- los parámetros verdaderos, iniciales y finales.

La curva inicial no explica correctamente las mediciones:

```text
coste inicial:
2753.255409952
```

Después de la optimización:

```text
coste final:
6.925793850
```

La curva final queda muy próxima a la curva verdadera y atraviesa de forma coherente la nube de puntos.

El panel de coste muestra todos los intentos de Levenberg-Marquardt.

Los pasos aceptados aparecen como reducciones válidas del coste. Los pasos rechazados muestran propuestas que no sustituyeron a la estimación actual.

La demostración contiene:

```text
15 intentos

11 pasos aceptados

4 pasos rechazados
```

El panel de diagnóstico muestra la evolución de:

```text
lambda
norma del incremento
norma del gradiente
número de condición
rho
```

La figura refuerza que la solución no se obtiene de una sola vez:

```text
curva inicial
→ propuesta
→ evaluación
→ aceptación o rechazo
→ nueva linealización
→ curva final
```

La parte final conecta el ajuste de cuatro parámetros con Graph SLAM:

```text
ajuste de curva:
pocos parámetros y muchos puntos

Graph SLAM:
muchas poses, landmarks y restricciones

estructura matemática:
residuos
jacobianos
Hessiana aproximada
actualizaciones iterativas
```

---

### 5.6.47. Vídeo o demostración visual

[06_optimizacion_iterativa.webm](https://github.com/user-attachments/assets/b33b0ae9-0c56-4b8d-b2fa-64b6da17b31f)

El vídeo recoge la demostración completa desde la generación de los datos hasta la convergencia de Levenberg-Marquardt.

La secuencia comienza mostrando la curva verdadera:

$$
y
=
1.8\sin(1.25x+0.45)+0.30
$$

Después aparecen progresivamente los 32 puntos con ruido determinista.

A continuación se muestra la estimación inicial:

$$
y
=
1.0\sin(1.0x+0.0)+0.70
$$

La curva inicial produce residuos grandes y un coste:

$$
F^{(0)}
=
2753.255409952
$$

La animación muestra entonces:

1. los residuos verticales;
2. el vector de errores;
3. el jacobiano;
4. la Hessiana aproximada;
5. el gradiente;
6. la actualización amortiguada;
7. la curva candidata;
8. el coste candidato;
9. la relación \(\rho\);
10. la decisión de aceptar o rechazar;
11. la actualización de \(\lambda\);
12. la siguiente linealización.

Cuando un paso reduce el coste:

```text
se acepta la curva candidata

la curva candidata se convierte
en la nueva estimación

lambda disminuye o se mantiene
```

Cuando un paso empeora el ajuste:

```text
se rechaza la curva candidata

la estimación anterior se conserva

lambda aumenta

el siguiente paso será más conservador
```

El vídeo incluye los:

```text
15 intentos
11 pasos aceptados
4 pasos rechazados
```

Mientras la curva se desplaza, la gráfica del coste se actualiza de forma simultánea.

El proceso matemático repetido es:

$$
\theta^{(t)}
\rightarrow
e^{(t)}
\rightarrow
J^{(t)}
\rightarrow
H^{(t)},g^{(t)}
\rightarrow
\Delta\theta^{(t)}
\rightarrow
\theta_{\mathrm{candidata}}
$$

El paso se acepta solo cuando la reducción real es positiva y la aproximación local resulta suficientemente fiable.

La secuencia termina con:

$$
\theta_{\mathrm{final}}
=
\begin{bmatrix}
1.808920\\
1.241056\\
0.484508\\
0.313520
\end{bmatrix}
$$

y:

$$
F_{\mathrm{final}}
=
6.925793850
$$

La comparación final es:

```text
curva inicial:
residuos grandes
coste alto
parámetros alejados

curva final:
residuos pequeños
coste bajo
parámetros próximos a los verdaderos
```

El vídeo termina conectando la demostración con SLAM:

```text
en el ajuste de curva
se actualizan cuatro parámetros

en Graph SLAM
se actualizan muchas poses y landmarks

en ambos casos:
linealizar
resolver
actualizar
evaluar
repetir
```

---

### 5.6.48. Resumen rápido

- Muchos problemas de SLAM son no lineales.
- Las rotaciones y composiciones de poses introducen no linealidad.
- Las proyecciones de cámara también son no lineales.
- Un optimizador parte de una estimación inicial.
- Cada iteración calcula residuos y coste.
- El problema se linealiza alrededor de la estimación actual.
- La linealización utiliza una expansión de Taylor.
- El jacobiano mide la sensibilidad de los residuos.
- El coste linealizado es cuadrático en el incremento.
- Gauss-Newton utiliza \(J^T\Omega J\).
- El gradiente aproximado es \(J^T\Omega e\).
- La actualización resuelve un sistema lineal.
- No debe calcularse la inversa explícita de la Hessiana.
- Levenberg-Marquardt añade amortiguación.
- Un damping grande produce pasos conservadores.
- Un damping pequeño se aproxima a Gauss-Newton.
- Los pasos deben evaluarse antes de aceptarse.
- La inicialización influye en la convergencia.
- Una mala inicialización puede causar divergencia.
- Los problemas no convexos pueden tener mínimos locales.
- La convergencia no garantiza un mínimo global.
- El coste por iteración ayuda a diagnosticar el proceso.
- Un coste decreciente suele indicar progreso.
- Las oscilaciones pueden indicar pasos demasiado grandes.
- Una matriz singular puede indicar falta de observabilidad.
- Las escalas incoherentes empeoran el condicionamiento.
- Las poses deben actualizarse respetando su geometría.
- Las rotaciones requieren normalización o herramientas de Lie.
- Los priors ayudan a eliminar libertades globales.
- En Graph SLAM se recalculan residuos y jacobianos.
- Cada arista aporta bloques al sistema lineal.
- La solución se obtiene mediante correcciones sucesivas.
- Los criterios de parada evitan iteraciones innecesarias.
- Deben controlarse valores `NaN` e infinitos.
- El ajuste de curvas es una analogía visual de la optimización de grafos.

---

### 5.6.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos que se recalculan en cada iteración |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Define el objetivo que debe disminuir |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Introduce los pesos \(\Omega\) del sistema |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | Elimina el gauge y evita una Hessiana singular |
| Descenso por gradiente | Utiliza únicamente la pendiente |
| Método de Newton | Utiliza gradiente y Hessiana |
| Gauss-Newton | Aproxima la Hessiana mediante \(J^T\Omega J\) |
| Levenberg-Marquardt | Añade amortiguación al sistema |
| Ajuste de curvas | Ejemplo visual de mínimos cuadrados no lineales |
| Bundle Adjustment | Optimiza poses de cámara y puntos 3D |
| Odometría visual | Requiere linealizar proyecciones y transformaciones |
| ICP | Ajusta transformaciones mediante iteraciones |
| Pose Graph SLAM | Optimiza simultáneamente muchas poses |
| Landmarks | Añaden variables y residuos no lineales |
| Cierres de ciclo | Introducen correcciones globales |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Repite linealización, resolución y actualización |

---

### 5.6.50. Siguiente lectura recomendada

Después de comprender la optimización iterativa, la continuidad natural es:

```text
residuos no lineales
→ linealización
→ jacobiano
→ sistema normal
→ incremento
→ actualización
→ nueva linealización
```

Las siguientes lecturas recomendadas son:

1. **Jacobianos de restricciones**  
   Para derivar cómo cambia cada residuo al modificar las variables.

2. **Gauss-Newton**  
   Para estudiar la construcción completa de \(H\) y \(g\).

3. **Levenberg-Marquardt**  
   Para controlar pasos inestables mediante amortiguación.

4. **Álgebras de Lie**  
   Para actualizar poses 2D y 3D respetando la geometría de las rotaciones.

5. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para aplicar el ciclo iterativo a un grafo completo de poses y restricciones.

> **Idea de continuidad:**  
> La optimización no lineal convierte repetidamente un problema complejo en una aproximación lineal local. Cada solución parcial actualiza las variables, reduce el coste y prepara una nueva linealización más cercana al mínimo.

---

<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

En un problema de optimización de grafos, cada restricción depende únicamente de un pequeño subconjunto de las variables.

Por ejemplo, una arista de odometría entre dos poses:

$$
x_i
\longleftrightarrow
x_j
$$

produce un residuo:

$$
e_{ij}(x_i,x_j)
$$

que depende de \(x_i\) y \(x_j\), pero no depende directamente de todas las demás poses del mapa.

Por ello, al calcular el jacobiano global:

$$
J
=
\frac{\partial e}{\partial x}
$$

la mayoría de sus bloques son cero.

```text
restricción local
→ pocas variables implicadas
→ pocos bloques no nulos
→ matriz dispersa
→ menor memoria
→ resolución más eficiente
```

Esta propiedad es una de las razones por las que los métodos de optimización de grafos pueden trabajar con trayectorias formadas por miles o millones de variables.

El patrón de ceros no es accidental. Refleja directamente la estructura del grafo.

```mermaid
flowchart LR
    G["Grafo de factores"]
    R["Dependencias locales"]
    J["Jacobiano disperso J"]
    H["Hessiana aproximada H = JᵀΩJ"]
    S["Sistema lineal disperso"]
    O["Actualización de las variables"]

    G --> R
    R --> J
    J --> H
    H --> S
    S --> O

    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

---

### 5.7.1. Idea central

En SLAM no todas las mediciones dependen de todas las variables.

Una medición de odometría entre \(x_i\) y \(x_j\) solo conecta esas dos poses.

Una observación de un landmark conecta:

```text
una pose
+
un landmark
```

Un prior suele afectar a una sola variable.

Por tanto, cada residuo aporta información únicamente a unos pocos bloques del sistema.

---

### 5.7.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir qué es un jacobiano;
2. interpretar una fila de un jacobiano;
3. interpretar una columna de un jacobiano;
4. distinguir derivadas escalares y jacobianos;
5. reconocer dependencias locales;
6. identificar qué variables afectan a un residuo;
7. entender los jacobianos por bloques;
8. construir conceptualmente un jacobiano global;
9. reconocer bloques estructuralmente nulos;
10. distinguir una matriz densa de una matriz dispersa;
11. interpretar un patrón de dispersión;
12. relacionar el patrón de \(J\) con el grafo;
13. comprender por qué un prior produce un bloque local;
14. comprender por qué una arista binaria produce dos bloques;
15. interpretar la estructura de una cadena de odometría;
16. interpretar el efecto de un cierre de ciclo;
17. construir la Hessiana aproximada;
18. comprender \(H=J^T\Omega J\);
19. interpretar los bloques diagonales de \(H\);
20. interpretar los bloques fuera de la diagonal;
21. entender por qué \(H\) es simétrica;
22. interpretar el vector \(g=J^T\Omega e\);
23. reconocer un sistema normal disperso;
24. comprender el ahorro de memoria;
25. comprender el ahorro computacional;
26. reconocer el fenómeno de *fill-in*;
27. entender la importancia del orden de variables;
28. interpretar la eliminación de variables;
29. comprender la factorización de Cholesky dispersa;
30. interpretar el complemento de Schur;
31. distinguir estructura pose-pose y pose-landmark;
32. comprender el papel de los bloques;
33. reconocer formatos de almacenamiento disperso;
34. distinguir COO, CSR y CSC;
35. comprender el cálculo de jacobianos analíticos;
36. comprender el cálculo de jacobianos numéricos;
37. comprender la diferenciación automática;
38. reconocer errores por dimensiones incorrectas;
39. reconocer errores por orden inconsistente;
40. reconocer ceros numéricos y ceros estructurales;
41. conectar la dispersión con Gauss-Newton;
42. conectar la dispersión con Levenberg-Marquardt;
43. conectar la dispersión con Graph SLAM;
44. conectar la dispersión con Bundle Adjustment;
45. interpretar la escalabilidad;
46. comprender la optimización incremental;
47. reconocer la relación con GTSAM;
48. reconocer la relación con g2o;
49. reconocer la relación con Ceres;
50. interpretar una figura conjunta de grafo y matriz dispersa.

---

### 5.7.3. De un residuo a su jacobiano

Sea un residuo vectorial:

$$
e_k(x)
\in
\mathbb{R}^{m_k}
$$

y un vector global de variables:

$$
x
\in
\mathbb{R}^{n}
$$

Su jacobiano es:

$$
J_k
=
\frac{\partial e_k}{\partial x}
\in
\mathbb{R}^{m_k\times n}
$$

Cada fila indica cómo cambia una componente del residuo.

Cada columna indica cómo cambia el residuo al modificar una componente de las variables.

---

### 5.7.4. Interpretación de una derivada parcial

El elemento:

$$
[J_k]_{pq}
=
\frac{\partial e_{k,p}}
{\partial x_q}
$$

mide la sensibilidad de la componente \(p\) del residuo respecto a la componente \(q\) del estado.

```text
valor grande:
pequeños cambios en la variable
alteran mucho el residuo

valor cercano a cero:
la influencia local es pequeña

cero estructural:
el residuo no depende de esa variable
```

---

### 5.7.5. Dependencia local

Supongamos un vector global de poses:

$$
X=
\begin{bmatrix}
x_0\\
x_1\\
x_2\\
x_3
\end{bmatrix}
$$

y una restricción:

$$
e_{12}=e_{12}(x_1,x_2)
$$

Entonces:

$$
\frac{\partial e_{12}}
{\partial x_0}
=
0
$$

y:

$$
\frac{\partial e_{12}}
{\partial x_3}
=
0
$$

Solo aparecen dos bloques no nulos:

$$
\frac{\partial e_{12}}
{\partial x_1}
$$

y:

$$
\frac{\partial e_{12}}
{\partial x_2}
$$

---

### 5.7.6. Residuo de una arista de pose

En un pose graph:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo puede escribirse como:

$$
e_{ij}
=
\operatorname{Log}
\left(
z_{ij}^{-1}
\oplus
\hat z_{ij}
\right)
$$

Este residuo depende de:

```text
pose de origen xi
pose de destino xj
medición zij
```

La medición es un dato fijo. Las variables optimizadas son \(x_i\) y \(x_j\).

---

### 5.7.7. Jacobianos locales de una arista

Se definen:

$$
A_{ij}
=
\frac{\partial e_{ij}}
{\partial x_i}
$$

$$
B_{ij}
=
\frac{\partial e_{ij}}
{\partial x_j}
$$

Si las poses pertenecen a \(SE(2)\), el residuo tiene normalmente tres componentes y cada pose tiene tres grados de libertad.

Por tanto:

$$
A_{ij},B_{ij}
\in
\mathbb{R}^{3\times3}
$$

---

### 5.7.8. Fila de bloques del jacobiano

Para la arista \((1,2)\), la fila de bloques es:

$$
J_{12}
=
\begin{bmatrix}
0
&
A_{12}
&
B_{12}
&
0
\end{bmatrix}
$$

Cada símbolo representa un bloque \(3\times3\).

La estructura indica:

```text
x0:
no participa

x1:
participa mediante A12

x2:
participa mediante B12

x3:
no participa
```

---

### 5.7.9. Jacobiano de un prior

Un prior sobre \(x_0\) tiene un residuo:

$$
e_0=e_0(x_0)
$$

Su fila de bloques es:

$$
J_0
=
\begin{bmatrix}
P_0
&
0
&
0
&
0
\end{bmatrix}
$$

donde:

$$
P_0
=
\frac{\partial e_0}
{\partial x_0}
$$

Un factor unario produce un único bloque no nulo.

---

### 5.7.10. Jacobiano de una cadena de poses

Consideremos:

```text
prior ─ x0 ─ x1 ─ x2 ─ x3
```

con restricciones:

```text
prior sobre x0
z01
z12
z23
```

El jacobiano por bloques tiene el patrón:

$$
J=
\begin{bmatrix}
P_0 & 0 & 0 & 0\\
A_{01} & B_{01} & 0 & 0\\
0 & A_{12} & B_{12} & 0\\
0 & 0 & A_{23} & B_{23}
\end{bmatrix}
$$

Los bloques alejados de la diagonal son cero.

---

### 5.7.11. Apilado de residuos

Todos los residuos se apilan:

$$
e(X)
=
\begin{bmatrix}
e_0\\
e_{01}\\
e_{12}\\
e_{23}
\end{bmatrix}
$$

El jacobiano global se obtiene apilando sus jacobianos locales:

$$
J=
\begin{bmatrix}
J_0\\
J_{01}\\
J_{12}\\
J_{23}
\end{bmatrix}
$$

El orden de las filas debe coincidir con el orden de los residuos.

---

### 5.7.12. Dimensiones del jacobiano global

Si existen:

- \(n\) poses 2D;
- tres componentes por pose;
- \(m\) restricciones de pose;
- tres componentes por residuo;

entonces:

$$
X\in\mathbb{R}^{3n}
$$

$$
e\in\mathbb{R}^{3m}
$$

y:

$$
J\in\mathbb{R}^{3m\times3n}
$$

A pesar de su tamaño, cada fila de bloques contiene muy pocos bloques no nulos.

---

### 5.7.13. Matriz densa

Una matriz densa almacena todos sus elementos:

$$
M=
\begin{bmatrix}
m_{11}&m_{12}&\cdots&m_{1n}\\
m_{21}&m_{22}&\cdots&m_{2n}\\
\vdots&\vdots&\ddots&\vdots\\
m_{n1}&m_{n2}&\cdots&m_{nn}
\end{bmatrix}
$$

Aunque muchos valores sean cero, una representación densa reserva memoria para todos ellos.

Para una matriz \(N\times N\), el almacenamiento crece aproximadamente como:

$$
O(N^2)
$$

---

### 5.7.14. Matriz dispersa

Una matriz dispersa contiene muchos ceros y almacena principalmente:

- valores no nulos;
- índices de fila;
- índices de columna;
- punteros de estructura.

Ejemplo:

$$
M=
\begin{bmatrix}
5&0&0&2\\
0&7&0&0\\
0&0&3&0\\
2&0&0&6
\end{bmatrix}
$$

Solo seis de sus dieciséis elementos son no nulos.

---

### 5.7.15. Densidad y dispersión

La densidad puede definirse como:

$$
\operatorname{densidad}(M)
=
\frac{\operatorname{nnz}(M)}
{\operatorname{filas}(M)\operatorname{columnas}(M)}
$$

donde:

$$
\operatorname{nnz}(M)
$$

es el número de elementos no nulos.

La dispersión puede expresarse como:

$$
\operatorname{dispersión}(M)
=
1-\operatorname{densidad}(M)
$$

---

### 5.7.16. Ceros estructurales

Un cero estructural aparece porque una función no depende de una variable.

Por ejemplo:

$$
e_{12}(x_1,x_2)
$$

no depende de \(x_5\).

Por tanto:

$$
\frac{\partial e_{12}}
{\partial x_5}
=
0
$$

independientemente del valor de las poses.

Ese cero está determinado por la topología del grafo.

---

### 5.7.17. Ceros numéricos

Un bloque que normalmente podría ser no nulo puede tomar accidentalmente valor cero en una configuración concreta.

Ejemplo:

$$
\frac{\partial e}{\partial x}
=
\cos(x)
$$

Para:

$$
x=\frac{\pi}{2}
$$

la derivada vale cero.

Sin embargo, la función sí depende de \(x\).

Este es un cero numérico, no estructural.

---

### 5.7.18. Patrón de dispersión

El patrón de dispersión indica qué posiciones pueden contener valores no nulos.

Puede representarse mediante:

```text
■ bloque no nulo
· bloque nulo
```

Para una cadena:

```text
       x0  x1  x2  x3

prior  ■   ·   ·   ·
z01    ■   ■   ·   ·
z12    ·   ■   ■   ·
z23    ·   ·   ■   ■
```

El valor exacto de cada bloque cambia durante la optimización, pero el patrón suele mantenerse.

---

### 5.7.19. El grafo determina el patrón

Cada factor indica qué variables participan en un residuo.

Por tanto:

```text
nodo variable
→ grupo de columnas

factor
→ grupo de filas

conexión factor-variable
→ bloque potencialmente no nulo
```

La matriz dispersa es otra forma de representar la conectividad del factor graph.

---

### 5.7.20. Efecto de un cierre de ciclo

Supongamos una cadena:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4
```

El jacobiano tiene bloques próximos a la diagonal.

Si se añade:

```text
x0 ───────────── x4
```

aparece una nueva fila con bloques en columnas alejadas:

```text
       x0  x1  x2  x3  x4

z40    ■   ·   ·   ·   ■
```

El cierre de ciclo añade una conexión de largo alcance.

---

### 5.7.21. Restricciones pose-landmark

Una observación puede depender de:

$$
e_{ik}=e_{ik}(x_i,l_k)
$$

donde:

- \(x_i\) es una pose;
- \(l_k\) es un landmark.

Su fila de bloques contiene:

```text
un bloque en las columnas de xi

un bloque en las columnas de lk
```

No depende directamente de las demás poses ni de los demás landmarks.

---

### 5.7.22. Estructura bipartita en SLAM con landmarks

Si el vector de estado se ordena como:

$$
X=
\begin{bmatrix}
x_0\\
x_1\\
\vdots\\
l_0\\
l_1\\
\vdots
\end{bmatrix}
$$

la Hessiana puede escribirse por bloques:

$$
H=
\begin{bmatrix}
H_{xx}&H_{xl}\\
H_{lx}&H_{ll}
\end{bmatrix}
$$

Esta estructura permite eliminar landmarks mediante el complemento de Schur.

---

### 5.7.23. Del jacobiano a la Hessiana aproximada

En Gauss-Newton:

$$
H
=
J^T\Omega J
$$

y:

$$
g
=
J^T\Omega e
$$

El sistema lineal es:

$$
H\Delta X=-g
$$

Si \(J\) es disperso y \(\Omega\) es bloque diagonal, \(H\) también suele ser dispersa.

---

### 5.7.24. Contribución de una arista a \(H\)

Para una restricción entre \(x_i\) y \(x_j\):

$$
J_{ij}
=
\begin{bmatrix}
A_{ij}&B_{ij}
\end{bmatrix}
$$

Su contribución local es:

$$
J_{ij}^T
\Omega_{ij}
J_{ij}
=
\begin{bmatrix}
A_{ij}^T\Omega_{ij}A_{ij}
&
A_{ij}^T\Omega_{ij}B_{ij}\\
B_{ij}^T\Omega_{ij}A_{ij}
&
B_{ij}^T\Omega_{ij}B_{ij}
\end{bmatrix}
$$

Estos cuatro bloques se insertan en las posiciones correspondientes a \(x_i\) y \(x_j\).

---

### 5.7.25. Bloques diagonales de \(H\)

El bloque:

$$
H_{ii}
$$

acumula información de todas las restricciones que afectan a \(x_i\).

Si una pose está conectada con muchas mediciones, su bloque diagonal recibe varias contribuciones.

Conceptualmente:

$$
H_{ii}
=
\sum_{k\in\mathcal{N}(i)}
J_{k,i}^T
\Omega_k
J_{k,i}
$$

---

### 5.7.26. Bloques fuera de la diagonal

El bloque:

$$
H_{ij}
$$

aparece cuando alguna restricción depende simultáneamente de \(x_i\) y \(x_j\).

Por tanto:

```text
arista entre xi y xj
→ bloque Hij potencialmente no nulo
```

Si no existe una relación directa, el bloque puede ser estructuralmente nulo antes de la factorización.

---

### 5.7.27. Simetría de la Hessiana

Como:

$$
H=J^T\Omega J
$$

y \(\Omega\) es simétrica:

$$
H^T=H
$$

Por bloques:

$$
H_{ji}=H_{ij}^T
$$

Solo es necesario almacenar una de las dos mitades cuando el formato y el algoritmo lo permiten.

---

### 5.7.28. Vector del gradiente

El vector:

$$
g=J^T\Omega e
$$

tiene un bloque por variable.

Cada factor añade contribuciones únicamente a las variables que conecta.

Para una arista \((i,j)\):

$$
g_i
\mathrel{+}=
A_{ij}^T\Omega_{ij}e_{ij}
$$

$$
g_j
\mathrel{+}=
B_{ij}^T\Omega_{ij}e_{ij}
$$

---

### 5.7.29. Ensamblaje local

No es necesario construir primero una matriz densa completa.

Cada factor puede calcular localmente:

```text
residuo
jacobianos
información
bloques de H
bloques de g
```

y acumularlos en el sistema global.

Esta operación se conoce como ensamblaje.

---

### 5.7.30. Sistema normal disperso

La actualización se obtiene resolviendo:

$$
H\Delta X=-g
$$

No se recomienda calcular:

$$
\Delta X=-H^{-1}g
$$

mediante una inversa explícita.

Se utilizan factorizaciones o solucionadores iterativos que aprovechan la dispersión.

---

### 5.7.31. Factorización de Cholesky

Si \(H\) es simétrica definida positiva, puede factorizarse como:

$$
H=LL^T
$$

Después se resuelven dos sistemas triangulares:

$$
Ly=-g
$$

$$
L^T\Delta X=y
$$

En el caso disperso, \(L\) también se almacena en un formato disperso.

---

### 5.7.32. Fill-in

Aunque \(H\) contenga muchos ceros, durante la factorización pueden aparecer nuevos elementos no nulos.

Este fenómeno se denomina:

```text
fill-in
```

Ejemplo conceptual:

```text
H original:
pocas conexiones

factor L:
conexiones adicionales
creadas por la eliminación
```

La cantidad de *fill-in* influye mucho en el tiempo y la memoria.

---

### 5.7.33. Orden de eliminación

El orden de las variables afecta al *fill-in*.

Dos órdenes diferentes pueden representar el mismo problema, pero producir factorizaciones con costes muy distintos.

```text
orden desfavorable
→ muchos nuevos bloques
→ más memoria
→ más operaciones

orden favorable
→ menos fill-in
→ resolución más rápida
```

---

### 5.7.34. Interpretación gráfica de la eliminación

Eliminar una variable conecta entre sí a sus vecinos restantes.

Si un nodo tiene vecinos:

```text
a
b
c
```

su eliminación puede crear conexiones:

```text
a-b
a-c
b-c
```

Por ello, eliminar primero nodos con muchos vecinos puede densificar el sistema rápidamente.

---

### 5.7.35. Ordenamientos aproximados

En sistemas dispersos se emplean heurísticas para reducir el *fill-in*.

La idea general es:

```text
elegir primero variables
cuya eliminación añada
pocas conexiones nuevas
```

No siempre se busca el orden óptimo exacto, porque encontrarlo puede ser costoso.

---

### 5.7.36. Complemento de Schur

En Bundle Adjustment o landmark SLAM:

$$
\begin{bmatrix}
H_{xx}&H_{xl}\\
H_{lx}&H_{ll}
\end{bmatrix}
\begin{bmatrix}
\Delta x\\
\Delta l
\end{bmatrix}
=
-
\begin{bmatrix}
g_x\\
g_l
\end{bmatrix}
$$

Si \(H_{ll}\) es fácil de invertir por bloques, pueden eliminarse los landmarks.

El sistema reducido es:

$$
\left(
H_{xx}
-
H_{xl}H_{ll}^{-1}H_{lx}
\right)
\Delta x
=
-
g_x
+
H_{xl}H_{ll}^{-1}g_l
$$

---

### 5.7.37. Por qué los landmarks son fáciles de eliminar

Si los landmarks no están conectados directamente entre sí, \(H_{ll}\) es bloque diagonal.

```text
landmark l0:
bloque propio

landmark l1:
bloque propio

landmark l2:
bloque propio
```

Cada bloque puede resolverse de forma independiente.

Esto convierte el complemento de Schur en una herramienta muy útil.

---

### 5.7.38. Ahorro de memoria

Supongamos una Hessiana con dimensión:

$$
N\times N
$$

Una representación densa almacena:

$$
N^2
$$

valores.

Una representación dispersa almacena aproximadamente:

$$
\operatorname{nnz}(H)
$$

valores, más sus índices.

Cuando:

$$
\operatorname{nnz}(H)\ll N^2
$$

el ahorro puede ser muy grande.

---

### 5.7.39. Escalabilidad

En una trayectoria con miles de poses, cada pose suele conectarse únicamente con:

- la pose anterior;
- la pose siguiente;
- algunos cierres de ciclo;
- algunas observaciones.

El número de conexiones crece mucho más lentamente que el número de pares posibles.

```text
pares posibles:
crecimiento cuadrático

conexiones reales:
crecimiento próximo al lineal
en muchos problemas
```

Esta localidad permite escalar.

---

### 5.7.40. Matrices por bloques

En SLAM conviene pensar en bloques, no en escalares aislados.

Para poses 2D:

```text
un bloque de variable:
3 componentes

un bloque de jacobiano:
3 × 3

un bloque de Hessiana:
3 × 3
```

Para poses 3D:

```text
un bloque de variable:
6 componentes locales

un bloque pose-pose:
6 × 6
```

Los landmarks pueden tener bloques de tamaño distinto.

---

### 5.7.41. Formato COO

El formato de coordenadas almacena tripletas:

```text
fila
columna
valor
```

Ejemplo:

```text
(0, 0, 5)
(0, 3, 2)
(1, 1, 7)
```

Es cómodo para construir una matriz acumulando contribuciones.

Después puede convertirse a otro formato más eficiente para resolver.

---

### 5.7.42. Formatos CSR y CSC

#### CSR

*Compressed Sparse Row* agrupa los elementos por filas.

Es útil para:

- multiplicaciones matriz-vector;
- acceso por filas;
- algunos solucionadores iterativos.

#### CSC

*Compressed Sparse Column* agrupa por columnas.

Es útil para:

- acceso por columnas;
- determinadas factorizaciones;
- interfaces con solucionadores directos dispersos.

---

### 5.7.43. Jacobianos analíticos, numéricos y automáticos

#### Analíticos

Se derivan manualmente.

```text
ventaja:
rápidos y precisos

riesgo:
errores de derivación
```

#### Numéricos

Se aproximan mediante diferencias finitas.

```text
ventaja:
fáciles de implementar

riesgo:
más evaluaciones y sensibilidad a epsilon
```

#### Diferenciación automática

El código del residuo se combina con reglas automáticas de derivación.

```text
ventaja:
reduce trabajo manual

coste:
mayor complejidad interna
```

---

### 5.7.44. Errores comunes

#### Construir una matriz densa por comodidad

Puede funcionar en ejemplos pequeños, pero no escala.

#### Perder el orden de las variables

Los bloques deben insertarse en las columnas correctas.

#### Confundir bloques cero con bloques pequeños

Un cero estructural expresa ausencia de dependencia.

#### Añadir bloques simétricos de forma incorrecta

Debe cumplirse:

$$
H_{ji}=H_{ij}^T
$$

#### Contar valores exactos en lugar del patrón

La dispersión debe analizarse según la estructura esperada.

#### Calcular la inversa explícita

Es preferible resolver el sistema.

#### Ignorar el fill-in

Una Hessiana dispersa puede producir una factorización mucho más densa.

#### Utilizar un orden de eliminación arbitrario

Puede aumentar mucho el coste.

#### Mezclar dimensiones de poses y landmarks

Los bloques no tienen siempre el mismo tamaño.

#### No comprobar la conectividad

Una componente desconectada puede introducir singularidades.

#### Olvidar el prior

El sistema puede conservar libertad de gauge.

#### Construir mal la matriz de información

Los pesos deben tener dimensiones compatibles con el residuo.

#### Duplicar contribuciones

Cada factor debe acumularse una vez.

#### No validar la simetría

Una Hessiana no simétrica suele indicar un error de ensamblaje.

#### Confundir jacobiano global y jacobiano local

Cada factor calcula pequeños bloques que después se insertan globalmente.

#### Dibujar solo valores y ocultar los bloques

La estructura por variables es esencial para interpretar SLAM.

---

### 5.7.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `07_matriz_dispersa_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/07_matriz_dispersa_slam.py)

El programa construye un pose graph en \(SE(2)\) formado por:

```text
6 poses

1 prior sobre x0

5 restricciones de odometría

2 cierres de ciclo
```

Después calcula:

```text
residuos de los factores

jacobianos locales

jacobiano global disperso

matriz de información global

Hessiana aproximada H = JᵀΩJ

gradiente g = JᵀΩe

patrones de dispersión escalares y por bloques

rango y nulidad con y sin prior

fill-in de diferentes órdenes de eliminación
```

La relación central es:

$$
\text{conectividad del grafo}
\longrightarrow
\text{dependencias locales}
\longrightarrow
\text{bloques no nulos de }J
\longrightarrow
\text{estructura dispersa de }H
$$

Los datos deterministas del ejemplo son:

```python
# ---------------------------------------------------------------------------

POSES_VERDADERAS = {
    "x0": np.array([0.00, 0.00, np.deg2rad(0.0)], dtype=float),
    "x1": np.array([1.35, 0.18, np.deg2rad(7.0)], dtype=float),
    "x2": np.array([2.62, 0.58, np.deg2rad(15.0)], dtype=float),
    "x3": np.array([3.70, 1.36, np.deg2rad(27.0)], dtype=float),
    "x4": np.array([4.25, 2.48, np.deg2rad(43.0)], dtype=float),
    "x5": np.array([3.55, 3.52, np.deg2rad(68.0)], dtype=float),
}

PERTURBACIONES_INICIALES = {
    "x0": np.array([0.00, 0.00, np.deg2rad(0.0)], dtype=float),
    "x1": np.array([0.06, -0.04, np.deg2rad(1.2)], dtype=float),
    "x2": np.array([0.10, -0.03, np.deg2rad(1.8)], dtype=float),
    "x3": np.array([0.12, 0.05, np.deg2rad(2.4)], dtype=float),
    "x4": np.array([0.05, 0.11, np.deg2rad(2.0)], dtype=float),
    "x5": np.array([-0.04, 0.12, np.deg2rad(1.5)], dtype=float),
}

POSE_PRIOR = np.array([0.0, 0.0, 0.0], dtype=float)
SIGMAS_PRIOR = np.array([0.08, 0.08, np.deg2rad(1.5)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.12, 0.12, np.deg2rad(3.0)], dtype=float)
SIGMAS_CIERRE = np.array([0.09, 0.09, np.deg2rad(2.0)], dtype=float)

ORDEN_FACTORES = [
    "prior_x0",
    "odom_01",
    "odom_12",
    "odom_23",
    "odom_34",
    "odom_45",
    "loop_50",
    "loop_14",
]

ORDEN_VARIABLES = ["x0", "x1", "x2", "x3", "x4", "x5"]

RUIDO_FACTORES = {
    "odom_01": np.array([0.015, -0.010, np.deg2rad(0.20)], dtype=float),
    "odom_12": np.array([-0.010, 0.008, np.deg2rad(-0.15)], dtype=float),
    "odom_23": np.array([0.012, 0.006, np.deg2rad(0.18)], dtype=float),
    "odom_34": np.array([-0.008, -0.012, np.deg2rad(-0.12)], dtype=float),
    "odom_45": np.array([0.006, 0.010, np.deg2rad(0.10)], dtype=float),
    "loop_50": np.array([0.045, -0.030, np.deg2rad(0.65)], dtype=float),
    "loop_14": np.array([-0.035, 0.025, np.deg2rad(-0.55)], dtype=float),
}

UMBRAL_NO_NULO = 1e-10
EPSILON_JACOBIANO = 1e-7


```

Las poses verdaderas son:

| Pose | \(x\) | \(y\) | Orientación |
|---|---:|---:|---:|
| `x0` | `0.000 m` | `0.000 m` | `0.000°` |
| `x1` | `1.350 m` | `0.180 m` | `7.000°` |
| `x2` | `2.620 m` | `0.580 m` | `15.000°` |
| `x3` | `3.700 m` | `1.360 m` | `27.000°` |
| `x4` | `4.250 m` | `2.480 m` | `43.000°` |
| `x5` | `3.550 m` | `3.520 m` | `68.000°` |

Las estimaciones iniciales incluyen perturbaciones pequeñas para que los residuos no sean todos nulos.

El orden de factores es:

```text
prior_x0
odom_01
odom_12
odom_23
odom_34
odom_45
loop_50
loop_14
```

El orden de las variables es:

```text
x0
x1
x2
x3
x4
x5
```

Cada pose tiene tres componentes:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

Por tanto, la dimensión del estado es:

$$
6\cdot3=18
$$

Cada uno de los ocho factores produce un residuo de tres componentes:

$$
8\cdot3=24
$$

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función transforma cualquier orientación al intervalo:

$$
[-\pi,\pi)
$$

Esto evita discontinuidades artificiales al comparar ángulos equivalentes.

---

#### Validación de una pose

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose (x, y, theta) y normaliza su orientación."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener exactamente tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

Cada pose debe:

- tener exactamente tres componentes;
- contener únicamente valores finitos;
- conservar la orientación normalizada.

---

#### Conversión entre poses y matrices de \(SE(2)\)

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea 3x3."""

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

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea válida en una pose 2D."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz de SE(2) debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-10):
        raise ValueError("La última fila no corresponde a una matriz homogénea.")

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

Una pose:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

se representa mediante:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

La función inversa recupera la traslación y calcula:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

---

#### Composición e inversión de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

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

La composición se calcula como:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

La inversa de:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

es:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Predicción relativa

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Calcula x_i^{-1} ⊕ x_j."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

La predicción de una medición entre \(x_i\) y \(x_j\) es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

Esta operación depende únicamente de las dos poses conectadas por el factor.

---

#### Residuo de una restricción relativa

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z_ij^{-1} ⊕ (x_i^{-1} ⊕ x_j)."""

    prediccion = calcular_prediccion_relativa(
        pose_origen,
        pose_destino,
    )
    error = componer_poses_se2(
        invertir_pose_se2(medicion),
        prediccion,
    )
    error[2] = normalizar_angulo(error[2])
    return error
```

El residuo binario es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

Por ello:

$$
e_{ij}=e_{ij}(x_i,x_j)
$$

y sus únicos bloques locales son:

$$
A_{ij}
=
\frac{\partial e_{ij}}
{\partial x_i}
$$

$$
B_{ij}
=
\frac{\partial e_{ij}}
{\partial x_j}
$$

---

#### Residuo del prior

```python
def calcular_residuo_prior(pose, medicion_prior):
    """Calcula prior^{-1} ⊕ x."""

    error = componer_poses_se2(
        invertir_pose_se2(medicion_prior),
        pose,
    )
    error[2] = normalizar_angulo(error[2])
    return error
```

El prior es un factor unario:

$$
e_0
=
z_0^{-1}\oplus x_0
$$

Solo depende de \(x_0\), por lo que su fila del jacobiano contiene un único bloque no nulo.

---

#### Covarianza diagonal

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se necesitan tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Las desviaciones estándar deben ser positivas y finitas.")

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
\Sigma
=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

El ejemplo utiliza distintas incertidumbres para:

```text
prior
odometría
cierres de ciclo
```

---

#### Matriz de información

```python
def calcular_matriz_informacion(covarianza):
    """Invierte una covarianza simétrica definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma 3x3.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.any(np.linalg.eigvalsh(covarianza) <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

La información se obtiene mediante:

$$
\Omega=\Sigma^{-1}
$$

Antes de invertir se comprueba que la covarianza sea:

- \(3\times3\);
- simétrica;
- definida positiva.

---

#### Estimaciones iniciales

```python
def crear_estimaciones_iniciales():
    """Crea estimaciones ligeramente perturbadas respecto a la trayectoria real."""

    estimaciones = {}

    for nombre in ORDEN_VARIABLES:
        estimaciones[nombre] = validar_pose(
            POSES_VERDADERAS[nombre] + PERTURBACIONES_INICIALES[nombre],
            nombre=f"estimación {nombre}",
        )

    return estimaciones
```

Cada estimación se obtiene sumando una perturbación determinista:

$$
x_i^{(0)}
=
x_i^{\mathrm{verdadera}}
+
\delta x_i
$$

Las orientaciones se normalizan después de aplicar la perturbación.

---

#### Creación de una medición relativa

```python
def crear_medicion_relativa(origen, destino, ruido):
    """Genera una medición relativa determinista a partir de poses verdaderas."""

    medicion_ideal = calcular_prediccion_relativa(
        POSES_VERDADERAS[origen],
        POSES_VERDADERAS[destino],
    )
    return componer_poses_se2(medicion_ideal, ruido)
```

La medición ideal es:

$$
z_{ij}^{\mathrm{ideal}}
=
(x_i^{\mathrm{verdadera}})^{-1}
\oplus
x_j^{\mathrm{verdadera}}
$$

Después se añade un error determinista:

$$
z_{ij}
=
z_{ij}^{\mathrm{ideal}}
\oplus
\delta z_{ij}
$$

Esto permite reproducir exactamente las mismas matrices en todas las ejecuciones.

---

#### Creación del pose graph

```python
def crear_pose_graph():
    """Construye seis poses, un prior, odometría y dos cierres de ciclo."""

    graph = nx.Graph()
    estimaciones = crear_estimaciones_iniciales()

    for nombre in ORDEN_VARIABLES:
        graph.add_node(
            nombre,
            node_type="pose",
            dimension=3,
            estimate=estimaciones[nombre].copy(),
            true_pose=POSES_VERDADERAS[nombre].copy(),
            label=nombre,
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    info_prior = calcular_matriz_informacion(cov_prior)

    graph.add_node(
        "prior_x0",
        node_type="prior_factor",
        factor_type="unary_prior",
        dimension=3,
        measurement=POSE_PRIOR.copy(),
        covariance=cov_prior,
        information=info_prior,
        label="prior",
    )
    graph.add_edge(
        "prior_x0",
        "x0",
        factor_name="prior_x0",
        factor_type="prior",
        variables=("x0",),
        measurement=POSE_PRIOR.copy(),
        covariance=cov_prior,
        information=info_prior,
    )

    factores_binarios = [
        ("odom_01", "x0", "x1", "odometry"),
        ("odom_12", "x1", "x2", "odometry"),
        ("odom_23", "x2", "x3", "odometry"),
        ("odom_34", "x3", "x4", "odometry"),
        ("odom_45", "x4", "x5", "odometry"),
        ("loop_50", "x5", "x0", "loop_closure"),
        ("loop_14", "x1", "x4", "loop_closure"),
    ]

    for factor_name, origen, destino, factor_type in factores_binarios:
        sigmas = (
            SIGMAS_ODOMETRIA
            if factor_type == "odometry"
            else SIGMAS_CIERRE
        )
        covarianza = crear_covarianza_diagonal(sigmas)
        informacion = calcular_matriz_informacion(covarianza)
        medicion = crear_medicion_relativa(
            origen,
            destino,
            RUIDO_FACTORES[factor_name],
        )

        graph.add_edge(
            origen,
            destino,
            factor_name=factor_name,
            factor_type=factor_type,
            variables=(origen, destino),
            measurement=medicion,
            covariance=covarianza,
            information=informacion,
        )

    graph.graph.update(
        {
            "factor_order": list(ORDEN_FACTORES),
            "variable_order": list(ORDEN_VARIABLES),
            "state_dimension": 3 * len(ORDEN_VARIABLES),
            "residual_dimension": 3 * len(ORDEN_FACTORES),
            "reference_frame": "x0 anclada mediante prior",
        }
    )

    return graph
```

El grafo contiene la cadena principal:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
```

El prior se conecta únicamente con `x0`:

```text
prior_x0 ─ x0
```

Los cierres de ciclo son:

```text
loop_50:
x5 ─ x0

loop_14:
x1 ─ x4
```

La estructura completa puede resumirse como:

```text
prior ─ x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
          ╲    ╲____________╱     ╱
           ╲_____________________╱
```

Cada nodo de pose almacena:

```text
node_type
dimension
estimate
true_pose
label
```

Cada factor almacena:

```text
factor_name
factor_type
variables
measurement
covariance
information
```

Los metadatos globales incluyen:

```text
orden de factores
orden de variables
dimensión del estado
dimensión del residuo
sistema de referencia
```

---

#### Extracción de estimaciones

```python
def obtener_estimaciones(graph):
    """Extrae las poses optimizables en un diccionario independiente."""

    return {
        nombre: validar_pose(graph.nodes[nombre]["estimate"], nombre)
        for nombre in ORDEN_VARIABLES
    }
```

La función devuelve un diccionario independiente con las seis poses optimizables.

El factor prior no forma parte del vector de estado.

---

#### Recuperación de un factor

```python
def obtener_factor(graph, factor_name):
    """Recupera los datos de un factor usando su nombre estable."""

    if factor_name == "prior_x0":
        datos = graph.get_edge_data("prior_x0", "x0")
        return dict(datos)

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("factor_name") == factor_name:
            resultado = dict(datos)
            resultado["origin"] = origen
            resultado["target"] = destino
            return resultado

    raise KeyError(f"No existe el factor {factor_name!r}.")
```

Los factores se recuperan mediante nombres estables.

Para los factores binarios se añaden también las etiquetas:

```text
origin
target
```

Esto permite consultar cualquier restricción sin depender del orden interno de `NetworkX`.

---

#### Cálculo del residuo de un factor

```python
def calcular_residuo_factor(graph, factor_name, estimaciones):
    """Evalúa el residuo de un factor con las estimaciones indicadas."""

    factor = obtener_factor(graph, factor_name)

    if factor_name == "prior_x0":
        return calcular_residuo_prior(
            estimaciones["x0"],
            factor["measurement"],
        )

    origen, destino = factor["variables"]
    return calcular_residuo_relativo(
        estimaciones[origen],
        estimaciones[destino],
        factor["measurement"],
    )
```

La función distingue dos casos:

```text
prior:
residuo unario sobre x0

odometría o cierre:
residuo binario entre dos poses
```

Los residuos calculados con las estimaciones iniciales son:

| Factor | Tipo | Variables | Residuo |
|---|---|---|---|
| `prior_x0` | `prior` | `x0` | `(0.000000, 0.000000, 0.000000°)` |
| `odom_01` | `odometry` | `x0`, `x1` | `(0.039549, -0.037152, 1.000000°)` |
| `odom_12` | `odometry` | `x1`, `x2` | `(0.052215, -0.037292, 0.750000°)` |
| `odom_23` | `odometry` | `x2`, `x3` | `(0.049887, 0.012863, 0.420000°)` |
| `odom_34` | `odometry` | `x3`, `x4` | `(0.019027, 0.054791, -0.280000°)` |
| `odom_45` | `odometry` | `x4`, `x5` | `(0.008527, 0.052844, -0.600000°)` |
| `loop_50` | `loop_closure` | `x5`, `x0` | `(-0.099039, 0.004252, -2.150000°)` |
| `loop_14` | `loop_closure` | `x1`, `x4` | `(0.125280, 0.013509, 1.350000°)` |

---

#### Jacobianos locales numéricos

```python
def calcular_jacobiano_local_numerico(
    graph,
    factor_name,
    estimaciones,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula los bloques locales del factor mediante diferencias centrales."""

    epsilon = float(epsilon)

    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    variables = tuple(factor["variables"])
    bloques = {}

    for variable in variables:
        bloque = np.zeros((3, 3), dtype=float)

        for componente in range(3):
            positivas = {
                nombre: pose.copy()
                for nombre, pose in estimaciones.items()
            }
            negativas = {
                nombre: pose.copy()
                for nombre, pose in estimaciones.items()
            }

            positivas[variable][componente] += epsilon
            negativas[variable][componente] -= epsilon
            positivas[variable][2] = normalizar_angulo(
                positivas[variable][2]
            )
            negativas[variable][2] = normalizar_angulo(
                negativas[variable][2]
            )

            residuo_positivo = calcular_residuo_factor(
                graph,
                factor_name,
                positivas,
            )
            residuo_negativo = calcular_residuo_factor(
                graph,
                factor_name,
                negativas,
            )

            diferencia = residuo_positivo - residuo_negativo
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[variable] = bloque

    return bloques
```

Cada bloque se calcula mediante diferencias centrales:

$$
\frac{\partial e_k}{\partial x_{i,q}}
\approx
\frac{
e_k(x_{i,q}+\varepsilon)
-
e_k(x_{i,q}-\varepsilon)
}{
2\varepsilon
}
$$

con:

```text
epsilon = 1e-7
```

Para un prior se genera un bloque:

$$
J_{\mathrm{prior}}
=
\begin{bmatrix}
P_0
\end{bmatrix}
$$

Para una restricción binaria se generan dos:

$$
J_{ij}
=
\begin{bmatrix}
A_{ij}&B_{ij}
\end{bmatrix}
$$

Las normas de los bloques calculados son:

| Factor | Bloques locales y norma de Frobenius |
|---|---|
| `prior_x0` | `x0`: `1.732050807` |
| `odom_01` | `x0`: `2.237789085`<br>`x1`: `1.732050807` |
| `odom_12` | `x1`: `2.210022623`<br>`x2`: `1.732050806` |
| `odom_23` | `x2`: `2.224769648`<br>`x3`: `1.732050805` |
| `odom_34` | `x3`: `2.150069764`<br>`x4`: `1.732050807` |
| `odom_45` | `x4`: `2.174074514`<br>`x5`: `1.732050809` |
| `loop_50` | `x5`: `5.345063157`<br>`x0`: `1.732050806` |
| `loop_14` | `x1`: `4.165885252`<br>`x4`: `1.732050806` |

---

#### Ensamblaje del sistema disperso

```python
def ensamblar_sistema_disperso(graph, estimaciones):
    """Ensambla e, J, Omega, H=JᵀOmegaJ y g=JᵀOmegae."""

    numero_factores = len(ORDEN_FACTORES)
    numero_variables = len(ORDEN_VARIABLES)
    dimension_residuo = 3 * numero_factores
    dimension_estado = 3 * numero_variables

    residuos = np.zeros(dimension_residuo, dtype=float)
    jacobiano = sparse.lil_matrix(
        (dimension_residuo, dimension_estado),
        dtype=float,
    )
    bloques_informacion = []
    jacobianos_locales = {}
    dependencias = {}

    indices_variables = {
        nombre: 3 * indice
        for indice, nombre in enumerate(ORDEN_VARIABLES)
    }

    for indice_factor, factor_name in enumerate(ORDEN_FACTORES):
        fila = 3 * indice_factor
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(
            graph,
            factor_name,
            estimaciones,
        )
        bloques = calcular_jacobiano_local_numerico(
            graph,
            factor_name,
            estimaciones,
        )

        residuos[fila : fila + 3] = residuo
        jacobianos_locales[factor_name] = {
            nombre: bloque.copy()
            for nombre, bloque in bloques.items()
        }
        dependencias[factor_name] = tuple(factor["variables"])

        for variable, bloque in bloques.items():
            columna = indices_variables[variable]
            jacobiano[
                fila : fila + 3,
                columna : columna + 3,
            ] = bloque

        bloques_informacion.append(
            sparse.csr_matrix(factor["information"])
        )

    jacobiano = jacobiano.tocsr()
    informacion = sparse.block_diag(
        bloques_informacion,
        format="csr",
    )
    hessiana = (jacobiano.T @ informacion @ jacobiano).tocsr()
    gradiente = np.asarray(
        jacobiano.T @ (informacion @ residuos),
        dtype=float,
    ).reshape(-1)

    coste = 0.5 * float(residuos @ (informacion @ residuos))

    return {
        "residuals": residuos,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "local_jacobians": jacobianos_locales,
        "dependencies": dependencias,
        "variable_indices": indices_variables,
    }
```

Esta es la función principal del apartado.

Primero reserva:

$$
e\in\mathbb{R}^{24}
$$

y un jacobiano disperso:

$$
J\in\mathbb{R}^{24\times18}
$$

Para cada factor:

1. calcula el residuo;
2. calcula sus bloques locales;
3. inserta el residuo en tres filas;
4. inserta cada bloque en las columnas de su variable;
5. añade la información del factor a una lista de bloques.

La información global es bloque diagonal:

$$
\Omega
=
\operatorname{diag}
\left(
\Omega_0,
\Omega_{01},
\ldots,
\Omega_{14}
\right)
$$

Después se calculan:

$$
H
=
J^T\Omega J
$$

$$
g
=
J^T\Omega e
$$

y el coste:

$$
F
=
\frac{1}{2}
e^T\Omega e
$$

El sistema obtenido tiene:

```text
e:
forma (24,)

J:
forma (24, 18)

Omega:
forma (24, 24)

H:
forma (18, 18)

g:
forma (18,)
```

El coste calculado es:


$$
F
=
3.066927058
$$

La norma del gradiente es:

$$
\lVert g
Vert_2
=
90.502197519
$$

---

#### Jacobiano global numérico independiente

```python
def construir_jacobiano_global_numerico(
    graph,
    estimaciones,
    incluir_prior=True,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula un jacobiano global independiente para validar el ensamblaje."""

    factores = (
        list(ORDEN_FACTORES)
        if incluir_prior
        else list(ORDEN_FACTORES[1:])
    )
    vector_base = np.concatenate(
        [estimaciones[nombre] for nombre in ORDEN_VARIABLES]
    )

    def vector_residuos(vector_estado):
        poses = {}
        for indice, nombre in enumerate(ORDEN_VARIABLES):
            inicio = 3 * indice
            poses[nombre] = validar_pose(
                vector_estado[inicio : inicio + 3],
                nombre,
            )
        return np.concatenate(
            [
                calcular_residuo_factor(graph, factor, poses)
                for factor in factores
            ]
        )

    jacobiano = np.zeros(
        (3 * len(factores), vector_base.size),
        dtype=float,
    )

    for columna in range(vector_base.size):
        positivo = vector_base.copy()
        negativo = vector_base.copy()
        positivo[columna] += epsilon
        negativo[columna] -= epsilon

        residuo_positivo = vector_residuos(positivo)
        residuo_negativo = vector_residuos(negativo)
        diferencia = residuo_positivo - residuo_negativo

        for inicio in range(2, diferencia.size, 3):
            diferencia[inicio] = normalizar_angulo(diferencia[inicio])

        jacobiano[:, columna] = diferencia / (2.0 * epsilon)

    return jacobiano
```

Esta función perturba directamente cada una de las 18 componentes del estado global.

Se utiliza como comprobación independiente del ensamblaje por bloques.

Con prior:

$$
J_{\mathrm{con}}
\in
\mathbb{R}^{24\times18}
$$

Sin prior:

$$
J_{\mathrm{sin}}
\in
\mathbb{R}^{21\times18}
$$

La validación exige que el jacobiano ensamblado coincida con el calculado globalmente mediante diferencias finitas.

---

#### Patrón de dispersión escalar

```python
def calcular_patron_dispersion(matriz, umbral=UMBRAL_NO_NULO):
    """Devuelve una matriz binaria que marca los elementos no nulos."""

    if sparse.issparse(matriz):
        densa = matriz.toarray()
    else:
        densa = np.asarray(matriz, dtype=float)

    if densa.ndim != 2:
        raise ValueError("La matriz debe ser bidimensional.")

    return np.abs(densa) > float(umbral)
```

Se marca como no nulo todo elemento que cumpla:

$$
|m_{ij}|>10^{-10}
$$

El resultado es una matriz booleana:

```text
True:
elemento no nulo

False:
elemento considerado cero
```

---

#### Métricas de dispersión

```python
def calcular_metricas_dispersion(matriz, umbral=UMBRAL_NO_NULO):
    """Calcula forma, nnz, densidad y dispersión."""

    patron = calcular_patron_dispersion(matriz, umbral)
    total = int(patron.size)
    nnz = int(np.count_nonzero(patron))
    densidad = nnz / total if total else 0.0

    return {
        "shape": tuple(int(valor) for valor in patron.shape),
        "nnz": nnz,
        "total": total,
        "density": float(densidad),
        "sparsity": float(1.0 - densidad),
    }
```

Para una matriz \(M\):

$$
\operatorname{nnz}(M)
=
\text{número de elementos no nulos}
$$

La densidad es:

$$
d(M)
=
\frac{
\operatorname{nnz}(M)
}{
\operatorname{filas}(M)
\operatorname{columnas}(M)
}
$$

La dispersión es:

$$
s(M)=1-d(M)
$$

Los resultados escalares son:

| Matriz | Forma | Elementos no nulos | Total | Densidad | Dispersión |
|---|---:|---:|---:|---:|---:|
| $J$ | `(24, 18)` | `87` | `432` | `20.14%` | `79.86%` |
| $H$ | `(18, 18)` | `152` | `324` | `46.91%` | `53.09%` |

---

#### Patrón por bloques del jacobiano

```python
def calcular_patron_bloques_jacobiano(dependencias):
    """Marca qué factores dependen de qué variables."""

    patron = np.zeros(
        (len(ORDEN_FACTORES), len(ORDEN_VARIABLES)),
        dtype=bool,
    )

    for fila, factor_name in enumerate(ORDEN_FACTORES):
        for variable in dependencias[factor_name]:
            patron[fila, ORDEN_VARIABLES.index(variable)] = True

    return patron
```

El patrón por bloques tiene:

```text
8 filas:
una por factor

6 columnas:
una por pose
```

Un bloque se marca como no nulo cuando el factor depende de la variable.

El patrón obtenido es:

| Factor | `x0` | `x1` | `x2` | `x3` | `x4` | `x5` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| `prior_x0` | ■ | · | · | · | · | · |
| `odom_01` | ■ | ■ | · | · | · | · |
| `odom_12` | · | ■ | ■ | · | · | · |
| `odom_23` | · | · | ■ | ■ | · | · |
| `odom_34` | · | · | · | ■ | ■ | · |
| `odom_45` | · | · | · | · | ■ | ■ |
| `loop_50` | ■ | · | · | · | · | ■ |
| `loop_14` | · | ■ | · | · | ■ | · |

El número de bloques no nulos es:

```text
15 de 48
```

---

#### Patrón por bloques de la Hessiana

```python
def calcular_patron_bloques_hessiana(graph):
    """Construye el patrón pose-pose inducido por los factores."""

    patron = np.eye(len(ORDEN_VARIABLES), dtype=bool)

    for factor_name in ORDEN_FACTORES[1:]:
        factor = obtener_factor(graph, factor_name)
        origen, destino = factor["variables"]
        i = ORDEN_VARIABLES.index(origen)
        j = ORDEN_VARIABLES.index(destino)
        patron[i, j] = True
        patron[j, i] = True

    return patron
```

La diagonal se marca para cada pose.

Cada restricción binaria añade:

```text
bloque Hii
bloque Hij
bloque Hji
bloque Hjj
```

El patrón pose-pose obtenido es:

| Variable | `x0` | `x1` | `x2` | `x3` | `x4` | `x5` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| `x0` | ■ | ■ | · | · | · | ■ |
| `x1` | ■ | ■ | ■ | · | ■ | · |
| `x2` | · | ■ | ■ | ■ | · | · |
| `x3` | · | · | ■ | ■ | ■ | · |
| `x4` | · | ■ | · | ■ | ■ | ■ |
| `x5` | ■ | · | · | · | ■ | ■ |

El número de bloques no nulos es:

```text
20 de 36
```

La simetría puede verse directamente:

$$
H_{ji}=H_{ij}^T
$$

---

#### Grafo de adyacencia de la Hessiana

```python
def construir_grafo_hessiana(graph):
    """Crea el grafo de adyacencia por bloques de la Hessiana."""

    h_graph = nx.Graph()
    h_graph.add_nodes_from(ORDEN_VARIABLES)

    for factor_name in ORDEN_FACTORES[1:]:
        factor = obtener_factor(graph, factor_name)
        origen, destino = factor["variables"]
        h_graph.add_edge(origen, destino, factor_name=factor_name)

    return h_graph
```

La Hessiana por bloques también puede interpretarse como un grafo:

```text
variable:
nodo

bloque Hij no nulo:
arista entre xi y xj
```

Los factores binarios determinan las aristas iniciales de este grafo.

---

#### Eliminación simbólica y fill-in

```python
def simular_eliminacion_simbolica(h_graph, orden):
    """Simula eliminación por bloques y cuenta las aristas de fill-in."""

    orden = list(orden)

    if set(orden) != set(h_graph.nodes()) or len(orden) != h_graph.number_of_nodes():
        raise ValueError("El orden debe contener todas las variables una vez.")

    trabajo = nx.Graph(h_graph)
    fill_edges = []
    history = []

    for paso, variable in enumerate(orden):
        vecinos = sorted(trabajo.neighbors(variable))
        nuevos = []

        for indice, origen in enumerate(vecinos):
            for destino in vecinos[indice + 1 :]:
                if not trabajo.has_edge(origen, destino):
                    trabajo.add_edge(origen, destino, fill_in=True)
                    arista = tuple(sorted((origen, destino)))
                    fill_edges.append(arista)
                    nuevos.append(arista)

        history.append(
            {
                "step": paso,
                "variable": variable,
                "neighbors": vecinos,
                "new_fill_edges": nuevos,
                "cumulative_fill_edges": list(fill_edges),
            }
        )
        trabajo.remove_node(variable)

    return {
        "order": orden,
        "fill_edges": fill_edges,
        "fill_count": len(fill_edges),
        "history": history,
    }
```

Cuando se elimina una variable, sus vecinos restantes deben conectarse entre sí.

Si una conexión todavía no existe, aparece una arista de:

```text
fill-in
```

La función registra en cada paso:

```text
variable eliminada
vecinos actuales
nuevas conexiones
fill-in acumulado
```

---

#### Orden de mínimo grado

```python
def calcular_orden_minimo_grado(h_graph):
    """Calcula una heurística sencilla de mínimo grado dinámico."""

    trabajo = nx.Graph(h_graph)
    orden = []

    while trabajo.nodes:
        variable = min(
            trabajo.nodes,
            key=lambda nodo: (trabajo.degree[nodo], nodo),
        )
        vecinos = list(trabajo.neighbors(variable))

        for indice, origen in enumerate(vecinos):
            for destino in vecinos[indice + 1 :]:
                trabajo.add_edge(origen, destino)

        orden.append(variable)
        trabajo.remove_node(variable)

    return orden
```

La heurística selecciona en cada paso la variable con menor grado actual.

Antes de eliminarla, conecta entre sí a sus vecinos, simulando el efecto de la factorización.

El orden calculado es:

```text
x0 → x2 → x3 → x1 → x4 → x5
```

---

#### Comparación de órdenes de eliminación

El orden favorable produce:

```text
orden: x0 → x2 → x3 → x1 → x4 → x5
fill-in: 2
aristas nuevas: x1-x5, x1-x3
```

El orden desfavorable produce:

```text
orden: x1 → x4 → x0 → x2 → x3 → x5
fill-in: 6
aristas nuevas: x0-x2, x0-x4, x2-x4, x0-x3, x2-x5, x3-x5
```

La topología del problema es la misma, pero el coste de la factorización puede cambiar según el orden.

---

#### Rango y libertad de gauge

```python
def analizar_rango_y_gauge(graph, estimaciones, sistema):
    """Compara el rango del jacobiano con y sin prior."""

    jacobiano_con_prior = sistema["jacobian"].toarray()
    jacobiano_sin_prior = construir_jacobiano_global_numerico(
        graph,
        estimaciones,
        incluir_prior=False,
    )

    rango_con = int(np.linalg.matrix_rank(jacobiano_con_prior, tol=1e-7))
    rango_sin = int(np.linalg.matrix_rank(jacobiano_sin_prior, tol=1e-7))
    dimension_estado = jacobiano_con_prior.shape[1]

    return {
        "with_prior": {
            "rank": rango_con,
            "nullity": dimension_estado - rango_con,
            "shape": jacobiano_con_prior.shape,
        },
        "without_prior": {
            "rank": rango_sin,
            "nullity": dimension_estado - rango_sin,
            "shape": jacobiano_sin_prior.shape,
        },
    }
```

Sin el prior se eliminan las tres filas del factor absoluto.

El pose graph relativo conserva tres libertades globales en \(SE(2)\):

```text
traslación global en x

traslación global en y

rotación global
```

Los resultados son:

| Situación | Forma del jacobiano | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(21, 18)` | `15` | `3` |
| Con prior | `(24, 18)` | `18` | `0` |

El prior sobre `x0` recupera el rango completo del estado.

---

#### Análisis completo de la estructura dispersa

```python
def analizar_estructura_dispersa(graph, sistema, estimaciones):
    """Calcula métricas escalares, por bloques, rango y fill-in."""

    j_metrics = calcular_metricas_dispersion(sistema["jacobian"])
    h_metrics = calcular_metricas_dispersion(sistema["hessian"])
    j_block_pattern = calcular_patron_bloques_jacobiano(
        sistema["dependencies"]
    )
    h_block_pattern = calcular_patron_bloques_hessiana(graph)

    h_graph = construir_grafo_hessiana(graph)
    orden_bueno = calcular_orden_minimo_grado(h_graph)
    orden_malo = ["x1", "x4", "x0", "x2", "x3", "x5"]
    eliminacion_buena = simular_eliminacion_simbolica(
        h_graph,
        orden_bueno,
    )
    eliminacion_mala = simular_eliminacion_simbolica(
        h_graph,
        orden_malo,
    )

    h_densa = sistema["hessian"].toarray()
    valores_singulares = np.linalg.svd(h_densa, compute_uv=False)
    positivos = valores_singulares[valores_singulares > 1e-10]
    condicion = (
        float(positivos[0] / positivos[-1])
        if positivos.size
        else float("inf")
    )

    return {
        "jacobian_metrics": j_metrics,
        "hessian_metrics": h_metrics,
        "jacobian_pattern": calcular_patron_dispersion(
            sistema["jacobian"]
        ),
        "hessian_pattern": calcular_patron_dispersion(
            sistema["hessian"]
        ),
        "jacobian_block_pattern": j_block_pattern,
        "hessian_block_pattern": h_block_pattern,
        "block_jacobian_nnz": int(np.count_nonzero(j_block_pattern)),
        "block_jacobian_total": int(j_block_pattern.size),
        "block_hessian_nnz": int(np.count_nonzero(h_block_pattern)),
        "block_hessian_total": int(h_block_pattern.size),
        "condition_number": condicion,
        "gauge": analizar_rango_y_gauge(graph, estimaciones, sistema),
        "good_elimination": eliminacion_buena,
        "bad_elimination": eliminacion_mala,
    }
```

La función reúne:

```text
métricas de J

métricas de H

patrones escalares

patrones por bloques

número de bloques no nulos

número de condición

rango y gauge

orden favorable

orden desfavorable

fill-in de ambos órdenes
```

El número de condición calculado para $H$ es:


$$
\kappa(H)
pprox
824.133279
$$

---

#### Serialización de matrices

```python
def _serializar_matriz(matriz):
    if sparse.issparse(matriz):
        matriz = matriz.toarray()
    return np.asarray(matriz).tolist()
```

Esta función convierte matrices densas o dispersas en listas independientes.

No dibuja ninguna figura; únicamente prepara los datos calculados para conservarlos en cada estado.

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    graph,
    sistema,
    analysis,
    visible_poses=0,
    visible_factors=0,
    active_factor=None,
    show_jacobian=False,
    show_hessian=False,
    show_block_grid=False,
    show_fill_in=False,
    elimination=None,
    elimination_step=None,
    show_connections=False,
):
    """Crea un fotograma autocontenido sin dibujarlo."""

    factor_names = list(ORDEN_FACTORES)
    variable_names = list(ORDEN_VARIABLES)

    active_j_blocks = []
    active_h_blocks = []

    if active_factor in factor_names:
        fila = factor_names.index(active_factor)
        for variable in sistema["dependencies"][active_factor]:
            columna = variable_names.index(variable)
            active_j_blocks.append((fila, columna))
            active_h_blocks.append((columna, columna))

        variables = sistema["dependencies"][active_factor]
        if len(variables) == 2:
            i = variable_names.index(variables[0])
            j = variable_names.index(variables[1])
            active_h_blocks.extend([(i, j), (j, i)])

    fill_edges = []
    eliminated_variables = []
    active_elimination_variable = None

    if elimination is not None and elimination_step is not None:
        step = min(
            int(elimination_step),
            len(elimination["history"]) - 1,
        )
        record = elimination["history"][step]
        fill_edges = list(record["cumulative_fill_edges"])
        eliminated_variables = elimination["order"][:step]
        active_elimination_variable = record["variable"]

    poses = {
        nombre: _serializar_matriz(graph.nodes[nombre]["estimate"])
        for nombre in variable_names
    }

    factors = []
    for factor_name in factor_names:
        factor = obtener_factor(graph, factor_name)
        factors.append(
            {
                "name": factor_name,
                "type": factor["factor_type"],
                "variables": list(factor["variables"]),
            }
        )

    return {
        "phase": phase,
        "message": message,
        "poses": poses,
        "factors": factors,
        "factor_names": factor_names,
        "variable_names": variable_names,
        "visible_poses": int(visible_poses),
        "visible_factors": int(visible_factors),
        "active_factor": active_factor,
        "show_jacobian": bool(show_jacobian),
        "show_hessian": bool(show_hessian),
        "show_block_grid": bool(show_block_grid),
        "show_fill_in": bool(show_fill_in),
        "show_connections": bool(show_connections),
        "jacobian_pattern": _serializar_matriz(
            analysis["jacobian_pattern"]
        ),
        "hessian_pattern": _serializar_matriz(
            analysis["hessian_pattern"]
        ),
        "jacobian_block_pattern": _serializar_matriz(
            analysis["jacobian_block_pattern"]
        ),
        "hessian_block_pattern": _serializar_matriz(
            analysis["hessian_block_pattern"]
        ),
        "active_j_blocks": [list(item) for item in active_j_blocks],
        "active_h_blocks": [list(item) for item in active_h_blocks],
        "fill_edges": [list(item) for item in fill_edges],
        "eliminated_variables": list(eliminated_variables),
        "active_elimination_variable": active_elimination_variable,
        "metrics": {
            "state_dimension": int(sistema["jacobian"].shape[1]),
            "residual_dimension": int(sistema["jacobian"].shape[0]),
            "factor_count": len(factor_names),
            "pose_count": len(variable_names),
            "cost": float(sistema["cost"]),
            "gradient_norm": float(np.linalg.norm(sistema["gradient"])),
            "jacobian_shape": list(analysis["jacobian_metrics"]["shape"]),
            "jacobian_nnz": int(analysis["jacobian_metrics"]["nnz"]),
            "jacobian_density": float(
                analysis["jacobian_metrics"]["density"]
            ),
            "hessian_shape": list(analysis["hessian_metrics"]["shape"]),
            "hessian_nnz": int(analysis["hessian_metrics"]["nnz"]),
            "hessian_density": float(
                analysis["hessian_metrics"]["density"]
            ),
            "block_jacobian_nnz": int(
                analysis["block_jacobian_nnz"]
            ),
            "block_jacobian_total": int(
                analysis["block_jacobian_total"]
            ),
            "block_hessian_nnz": int(
                analysis["block_hessian_nnz"]
            ),
            "block_hessian_total": int(
                analysis["block_hessian_total"]
            ),
            "rank_without_prior": int(
                analysis["gauge"]["without_prior"]["rank"]
            ),
            "nullity_without_prior": int(
                analysis["gauge"]["without_prior"]["nullity"]
            ),
            "rank_with_prior": int(
                analysis["gauge"]["with_prior"]["rank"]
            ),
            "nullity_with_prior": int(
                analysis["gauge"]["with_prior"]["nullity"]
            ),
            "condition_number": float(analysis["condition_number"]),
            "good_fill_count": int(
                analysis["good_elimination"]["fill_count"]
            ),
            "bad_fill_count": int(
                analysis["bad_elimination"]["fill_count"]
            ),
            "good_order": list(
                analysis["good_elimination"]["order"]
            ),
            "bad_order": list(
                analysis["bad_elimination"]["order"]
            ),
        },
    }
```

Cada estado guarda:

```text
poses

factores visibles

factor activo

patrón de J

patrón de H

bloques activos

aristas de fill-in

variables eliminadas

métricas del sistema
```

Cuando un factor está activo, se identifican automáticamente sus bloques en $J$ y sus contribuciones simétricas en $H$.

---

#### Secuencia completa de estados

```python
def crear_estados_animacion(graph, sistema, analysis):
    """Crea una secuencia didáctica completa para el apartado 5.7."""

    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    graph=graph,
                    sistema=sistema,
                    analysis=analysis,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Cada factor depende de pocas variables: esa localidad crea matrices dispersas.",
        repeat=3,
    )

    for count in range(1, len(ORDEN_VARIABLES) + 1):
        add(
            "poses",
            "Se incorporan las poses que forman el vector global de estado.",
            visible_poses=count,
        )

    add(
        "prior",
        "El prior solo depende de x0 y ocupa un único bloque del jacobiano.",
        repeat=3,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=1,
        active_factor="prior_x0",
        show_jacobian=True,
        show_block_grid=True,
    )

    for factor_index, factor_name in enumerate(ORDEN_FACTORES[1:], start=2):
        factor = obtener_factor(graph, factor_name)
        variables = factor["variables"]
        factor_type = factor["factor_type"]
        message = (
            f"{factor_name} conecta {variables[0]} y {variables[1]}: "
            "solo aparecen dos bloques en su fila."
        )
        if factor_type == "loop_closure":
            message = (
                f"{factor_name} es un cierre de ciclo: añade bloques "
                "alejados en la estructura."
            )

        add(
            "factor",
            message,
            repeat=2,
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=factor_index,
            active_factor=factor_name,
            show_jacobian=True,
            show_block_grid=True,
        )

    add(
        "jacobian",
        "El jacobiano global es grande, pero la mayoría de sus bloques son cero.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_block_grid=True,
    )

    add(
        "normal_equations",
        "Gauss-Newton forma H=JᵀΩJ y g=JᵀΩe mediante contribuciones locales.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
    )

    for factor_index, factor_name in enumerate(ORDEN_FACTORES):
        add(
            "assembly",
            "Cada factor añade pequeños bloques simétricos a la Hessiana global.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            active_factor=factor_name,
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
        )

    add(
        "gauge",
        "Sin prior quedan tres direcciones de gauge; con prior el sistema recupera rango completo.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        active_factor="prior_x0",
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
    )

    good_elimination = analysis["good_elimination"]
    for step in range(len(good_elimination["history"])):
        add(
            "good_elimination",
            "Un orden de mínimo grado reduce las conexiones nuevas durante la eliminación.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
            show_fill_in=True,
            elimination=good_elimination,
            elimination_step=step,
        )

    bad_elimination = analysis["bad_elimination"]
    for step in range(len(bad_elimination["history"])):
        add(
            "bad_elimination",
            "Un orden desfavorable crea más fill-in y aumenta el coste de la factorización.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
            show_fill_in=True,
            elimination=bad_elimination,
            elimination_step=step,
        )

    add(
        "connections",
        "GTSAM, g2o y Ceres explotan esta estructura local y dispersa.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
        show_connections=True,
    )

    add(
        "summary",
        "La topología del grafo se convierte directamente en el patrón de J y H.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
        show_connections=True,
    )

    for index, state in enumerate(states, start=1):
        state["step"] = index
        state["total_steps"] = len(states)

    return states
```

La secuencia muestra:

1. la idea de dependencia local;
2. la aparición de las seis poses;
3. el bloque producido por el prior;
4. los dos bloques de cada restricción de odometría;
5. los bloques alejados producidos por los cierres;
6. el jacobiano global;
7. la construcción de $H$ y \(g\);
8. la contribución de cada factor;
9. el rango con y sin prior;
10. un orden de eliminación favorable;
11. un orden desfavorable;
12. la relación con GTSAM, g2o y Ceres;
13. el resumen final.

La demostración contiene:


```text
66 estados
```

---

#### Validación del pose graph

```python
def validar_grafo(graph):
    """Valida la estructura del pose graph y sus factores."""

    poses = [
        nodo
        for nodo, datos in graph.nodes(data=True)
        if datos.get("node_type") == "pose"
    ]

    if sorted(poses) != sorted(ORDEN_VARIABLES):
        raise ValueError("El conjunto de poses no coincide con el esperado.")
    if not nx.is_connected(graph):
        raise ValueError("El grafo completo debe ser conectado.")
    if graph.degree["prior_x0"] != 1:
        raise ValueError("El factor prior debe ser unario.")

    nombres_factores = {
        datos.get("factor_name")
        for _, _, datos in graph.edges(data=True)
    }
    if nombres_factores != set(ORDEN_FACTORES):
        raise ValueError("Los factores del grafo no coinciden con el orden esperado.")

    for factor_name in ORDEN_FACTORES:
        factor = obtener_factor(graph, factor_name)
        informacion = factor["information"]
        covarianza = factor["covariance"]

        if not np.allclose(
            covarianza @ informacion,
            np.eye(3),
            atol=1e-9,
        ):
            raise ValueError(f"Covarianza e información inconsistentes en {factor_name}.")
```

La validación comprueba:

- que existan exactamente las seis poses previstas;
- que el grafo completo sea conectado;
- que el prior tenga grado uno;
- que estén presentes los ocho factores;
- que cada covarianza e información sean coherentes;
- que se cumpla aproximadamente:

$$
\Sigma_k\Omega_k=I
$$

---

#### Validación de la estructura dispersa

```python
def validar_estructura_dispersa(graph, sistema, analysis):
    """Comprueba dimensiones, patrones, simetría, rango y fill-in."""

    j = sistema["jacobian"]
    h = sistema["hessian"]
    omega = sistema["information"]
    e = sistema["residuals"]
    g = sistema["gradient"]

    if j.shape != (24, 18):
        raise ValueError("El jacobiano debe tener forma 24x18.")
    if h.shape != (18, 18):
        raise ValueError("La Hessiana debe tener forma 18x18.")
    if omega.shape != (24, 24):
        raise ValueError("La información global debe tener forma 24x24.")
    if e.shape != (24,) or g.shape != (18,):
        raise ValueError("Las dimensiones de e o g no son correctas.")

    if not np.allclose(h.toarray(), h.toarray().T, atol=1e-9):
        raise ValueError("La Hessiana debe ser simétrica.")

    h_recalculada = j.T @ omega @ j
    g_recalculado = np.asarray(j.T @ (omega @ e)).reshape(-1)

    if not np.allclose(h.toarray(), h_recalculada.toarray(), atol=1e-9):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(g, g_recalculado, atol=1e-9):
        raise ValueError("g no coincide con JᵀΩe.")

    estimaciones = obtener_estimaciones(graph)
    jacobiano_global = construir_jacobiano_global_numerico(
        graph,
        estimaciones,
        incluir_prior=True,
    )

    if not np.allclose(j.toarray(), jacobiano_global, atol=3e-6, rtol=3e-6):
        raise ValueError("El jacobiano ensamblado no coincide con el global numérico.")

    patron_bloques = analysis["jacobian_block_pattern"]
    for fila, factor_name in enumerate(ORDEN_FACTORES):
        variables = set(sistema["dependencies"][factor_name])
        for columna, variable in enumerate(ORDEN_VARIABLES):
            esperado = variable in variables
            if bool(patron_bloques[fila, columna]) != esperado:
                raise ValueError("El patrón por bloques no refleja las dependencias.")

    if analysis["gauge"]["without_prior"]["nullity"] != 3:
        raise ValueError("Sin prior deben existir tres grados de gauge en SE(2).")
    if analysis["gauge"]["with_prior"]["nullity"] != 0:
        raise ValueError("El prior debe eliminar la nulidad global.")

    if analysis["good_elimination"]["fill_count"] >= analysis["bad_elimination"]["fill_count"]:
        raise ValueError("El orden bueno debe producir menos fill-in que el malo.")

    if not (0.0 < analysis["jacobian_metrics"]["density"] < 1.0):
        raise ValueError("La densidad del jacobiano debe estar entre cero y uno.")
    if not (0.0 < analysis["hessian_metrics"]["density"] < 1.0):
        raise ValueError("La densidad de la Hessiana debe estar entre cero y uno.")
```

Se comprueba:

```text
J:
24 × 18

H:
18 × 18

Omega:
24 × 24

e:
24 componentes

g:
18 componentes
```

También se valida:

$$
H=H^T
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

El jacobiano ensamblado debe coincidir con el jacobiano global numérico.

El patrón por bloques debe reproducir exactamente las dependencias de los factores.

Además:

```text
nulidad sin prior = 3

nulidad con prior = 0

fill-in favorable < fill-in desfavorable
```

---

#### Validación completa

```python
def validar_resultados(graph, sistema, analysis, states):
    """Ejecuta todas las validaciones matemáticas y didácticas."""

    validar_grafo(graph)
    validar_estructura_dispersa(graph, sistema, analysis)

    if not np.isfinite(sistema["cost"]) or sistema["cost"] < 0.0:
        raise ValueError("El coste debe ser finito y no negativo.")
    if not np.all(np.isfinite(sistema["gradient"])):
        raise ValueError("El gradiente debe contener valores finitos.")
    if len(states) < 60:
        raise ValueError("La demostración debe contener al menos sesenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1].get("show_jacobian"):
        raise ValueError("La imagen final debe mostrar el jacobiano.")
    if not states[-1].get("show_hessian"):
        raise ValueError("La imagen final debe mostrar la Hessiana.")
    if not states[-1].get("show_connections"):
        raise ValueError("La imagen final debe mostrar las conexiones.")

    return {
        "factor_count": len(ORDEN_FACTORES),
        "pose_count": len(ORDEN_VARIABLES),
        "state_count": len(states),
        "cost": float(sistema["cost"]),
        "jacobian_nnz": int(analysis["jacobian_metrics"]["nnz"]),
        "hessian_nnz": int(analysis["hessian_metrics"]["nnz"]),
        "good_fill": int(analysis["good_elimination"]["fill_count"]),
        "bad_fill": int(analysis["bad_elimination"]["fill_count"]),
    }
```

La validación final exige:

- coste finito y no negativo;
- gradiente finito;
- al menos sesenta estados;
- presencia del jacobiano en el resultado final;
- presencia de la Hessiana;
- presencia de las conexiones con bibliotecas de optimización.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Poses | `6` |
| Factores | `8` |
| Estados | `66` |
| Coste | `3.066927058` |
| $\operatorname{nnz}(J)$ | `87` |
| $\operatorname{nnz}(H)$ | `152` |
| Fill-in favorable | `2` |
| Fill-in desfavorable | `6` |
| Densidad de $J$ | `20.14%` |
| Densidad de $H$ | `46.91%` |
| Rango sin prior | `15` |
| Nulidad sin prior | `3` |
| Rango con prior | `18` |
| Nulidad con prior | `0` |

La idea central del código es:

```text
cada factor depende de pocas poses

cada dependencia crea un bloque no nulo

los bloques locales se ensamblan
en una matriz global dispersa

la Hessiana conserva la conectividad
del pose graph

el orden de eliminación determina
cuánto fill-in aparece
```

---

### 5.7.46. Resultado visual

![Jacobianos y estructura dispersa en SLAM](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/07_matriz_dispersa_slam.png)

La imagen final presenta tres zonas relacionadas.

#### Panel izquierdo: métricas del sistema

Resume:

```text
6 poses

8 factores

dimensión del estado = 18

dimensión del residuo = 24

nnz(J) = 87

densidad de J = 20.1 %

nnz(H) = 152

densidad de H = 46.9 %
```

También muestra que:

```text
sin prior:
rango 15
nulidad 3

con prior:
rango 18
nulidad 0
```

#### Panel central: pose graph

El grafo contiene:

- poses azules;
- `x0` resaltada por el prior;
- odometría en verde;
- cierres de ciclo discontinuos;
- orientaciones de las poses;
- etiquetas de los factores.

La cadena de odometría produce dependencias próximas entre poses consecutivas.

Los cierres `loop_50` y `loop_14` conectan poses alejadas y añaden bloques fuera de la banda principal.

#### Panel derecho superior: jacobiano global

Las filas están agrupadas por factores y las columnas por poses.

El prior ocupa únicamente las columnas de `x0`.

Cada restricción binaria ocupa dos grupos de columnas.

Las grandes zonas blancas son ceros estructurales: esos factores no dependen de esas poses.

#### Panel derecho inferior: Hessiana aproximada

La matriz:

$$
H=J^T\Omega J
$$

es simétrica.

Los bloques diagonales reúnen información de cada pose.

Los bloques fuera de la diagonal representan acoplamientos entre poses conectadas.

La imagen permite observar directamente:

```text
arista en el pose graph
↔
bloques no nulos en J
↔
bloques simétricos en H
```

La comparación visual refuerza que el sistema puede ser grande sin ser denso.

---

### 5.7.47. Vídeo o demostración visual

[07_matriz_dispersa_slam.webm](https://github.com/user-attachments/assets/f4cf58f1-9215-431c-9b4b-ff81b4d307b7)

El vídeo recoge toda la demostración desde la creación de las poses hasta la comparación de órdenes de eliminación.

La secuencia comienza mostrando la idea:

```text
cada factor depende
de unas pocas variables
```

Después aparecen progresivamente:

```text
x0
x1
x2
x3
x4
x5
```

Al añadir el prior sobre `x0`, la animación resalta:

```text
una fila de factor

un único bloque no nulo
en las columnas de x0
```

Después se incorporan las restricciones de odometría.

Para cada arista:

```text
xi ─ xj
```

se resaltan dos bloques:

$$
\frac{\partial e_{ij}}{\partial x_i}
$$

y:

$$
\frac{\partial e_{ij}}{\partial x_j}
$$

La matriz se completa factor a factor:

```text
odom_01
odom_12
odom_23
odom_34
odom_45
```

A continuación aparecen los cierres de ciclo:

```text
loop_50:
x5 ─ x0

loop_14:
x1 ─ x4
```

Estos factores añaden bloques en columnas alejadas.

La animación termina de construir:

$$
J\in\mathbb{R}^{24\times18}
$$

con:

```text
87 elementos no nulos

densidad del 20.1 %
```

Después se muestra la transición:

$$
J
\longrightarrow
H=J^T\Omega J
$$

Cada factor aporta bloques locales:

$$
A^T\Omega A
$$

$$
A^T\Omega B
$$

$$
B^T\Omega A
$$

$$
B^T\Omega B
$$

La animación resalta la simetría:

$$
H_{ji}=H_{ij}^T
$$

y las métricas:

```text
H:
18 × 18

152 elementos no nulos

densidad del 46.9 %
```

La siguiente fase compara el sistema sin prior y con prior:

```text
sin prior:
rango 15
nulidad 3

con prior:
rango 18
nulidad 0
```

Después se simula la eliminación simbólica.

Con el orden favorable:

```text
x0 → x2 → x3 → x1 → x4 → x5
fill-in = 2
```

se crean pocas conexiones nuevas.

Con el orden desfavorable:

```text
x1 → x4 → x0 → x2 → x3 → x5
fill-in = 6
```

la matriz se densifica más durante la eliminación.

El vídeo finaliza conectando la demostración con:

```text
GTSAM

g2o

Ceres

SLAM a gran escala
```

La idea final es:

```text
la topología del grafo
determina la estructura de J

la estructura de J
determina la estructura de H

la dispersión reduce memoria y cálculo

un buen orden de eliminación
reduce el fill-in
```

---

### 5.7.48. Resumen rápido

- El jacobiano mide cómo cambian los residuos.
- Cada fila corresponde a componentes de un factor.
- Cada columna corresponde a componentes de variables.
- Una restricción local depende de pocas variables.
- Una arista pose-pose genera dos bloques no nulos.
- Un prior genera un único bloque.
- Una observación pose-landmark genera dos bloques.
- Los demás bloques son ceros estructurales.
- El patrón de dispersión refleja el factor graph.
- Una cadena produce una estructura próxima a la diagonal.
- Un cierre de ciclo añade conexiones de largo alcance.
- El jacobiano global se obtiene apilando jacobianos locales.
- La información suele ser bloque diagonal por factores.
- Gauss-Newton construye \(H=J^T\Omega J\).
- El gradiente aproximado es \(g=J^T\Omega e\).
- Cada factor aporta pequeños bloques a \(H\) y \(g\).
- Los bloques diagonales acumulan información local.
- Los bloques fuera de la diagonal representan acoplamientos.
- La Hessiana aproximada es simétrica.
- El sistema normal puede resolverse de forma dispersa.
- No debe calcularse una inversa explícita.
- Cholesky dispersa aprovecha la estructura.
- La factorización puede introducir *fill-in*.
- El orden de eliminación influye en el *fill-in*.
- Eliminar una variable conecta a sus vecinos.
- Los buenos ordenamientos reducen memoria y operaciones.
- El complemento de Schur elimina landmarks eficientemente.
- Los landmarks suelen formar un bloque fácil de resolver.
- Una representación densa almacena muchos ceros innecesarios.
- Una representación dispersa guarda valores e índices.
- COO es cómodo para ensamblar.
- CSR agrupa por filas.
- CSC agrupa por columnas.
- Los bloques permiten respetar las dimensiones geométricas.
- Las poses 2D suelen producir bloques \(3\times3\).
- Las poses 3D suelen utilizar incrementos de seis componentes.
- Los jacobianos pueden ser analíticos, numéricos o automáticos.
- Los jacobianos analíticos deben validarse.
- Los ceros numéricos no deben confundirse con ceros estructurales.
- La dispersión permite abordar SLAM a gran escala.
- La conectividad del grafo determina la conectividad de la Hessiana.
- El prior evita singularidades de gauge.
- La estructura dispersa se mantiene entre iteraciones.
- Los valores cambian, pero muchas posiciones siguen siendo cero.
- La optimización incremental reutiliza estructura e información.
- GTSAM trabaja con factores y eliminación.
- g2o está orientado a optimización de grafos dispersos.
- Ceres permite construir problemas de mínimos cuadrados por bloques.
- El grafo y la matriz son dos vistas del mismo problema.
- La eficiencia surge de explotar la localidad.

---

### 5.7.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | La conectividad de factores determina los bloques no nulos |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Cada residuo aporta filas al jacobiano |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | El sistema disperso procede del coste global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Las matrices de información ponderan los bloques |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | El prior añade un bloque local y elimina el gauge |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Cada iteración reconstruye o actualiza el sistema lineal |
| Gauss-Newton | Utiliza \(H=J^T\Omega J\) |
| Levenberg-Marquardt | Añade amortiguación a una Hessiana dispersa |
| Pose Graph SLAM | Produce bloques pose-pose |
| Landmark SLAM | Produce bloques pose-landmark |
| Bundle Adjustment | Utiliza el complemento de Schur |
| Cierres de ciclo | Añaden bloques alejados de la diagonal |
| Optimización incremental | Reutiliza factorizaciones y estructura |
| SLAM a gran escala | Depende del almacenamiento y resolución dispersos |
| GTSAM | Relaciona factores, eliminación y sistemas dispersos |
| g2o | Organiza vértices, aristas y bloques de optimización |
| Ceres Solver | Construye mínimos cuadrados no lineales mediante bloques residuales |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam) | Combina grafo, jacobianos, Hessiana y resolución dispersa |

---

### 5.7.50. Siguiente lectura recomendada

Después de comprender los jacobianos y la dispersión, la continuidad natural es:

```text
factor local
→ jacobianos locales
→ ensamblaje global
→ Hessiana dispersa
→ orden de eliminación
→ factorización
→ actualización
```

Las siguientes lecturas recomendadas son:

1. **Gauss-Newton por bloques**  
   Para construir \(H\) y \(g\) directamente desde cada factor.

2. **Factorización de Cholesky dispersa**  
   Para resolver sistemas simétricos sin almacenar ceros.

3. **Ordenamiento y fill-in**  
   Para comprender por qué el mismo problema puede tener costes de resolución muy diferentes.

4. **Complemento de Schur**  
   Para eliminar landmarks en Bundle Adjustment y Landmark SLAM.

5. **Optimización incremental**  
   Para actualizar solo las partes afectadas cuando llegan nuevas mediciones.

6. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#62-graph-slam)  
   Para integrar residuos, jacobianos, información, priors y resolución dispersa.

> **Idea de continuidad:**  
> Cada factor aporta una pequeña pieza del sistema. La suma de todas esas piezas crea una matriz global grande, pero muy dispersa. Explotar esa estructura es lo que convierte la optimización de grafos en una herramienta viable para SLAM a gran escala.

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