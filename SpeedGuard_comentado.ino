// Bibliotecas utilizadas:
// Servo.h controla o servomotor;
// Wire.h permite a comunicacao I2C;
// LiquidCrystal_I2C.h controla o display LCD com adaptador I2C.

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ==========================================
// SPEEDGUARD - VERSAO CORRIGIDA
// ==========================================

// Mapeamento dos pinos do Arduino.
// Cada HC-SR04 possui TRIG (envia o pulso ultrassonico)
// e ECHO (recebe o retorno do pulso).

const byte TRIG1 = 8;
const byte ECHO1 = 7;
const byte TRIG2 = 10;
const byte ECHO2 = 11;

// Entradas analogicas: o LDR identifica a luminosidade
// e o potenciometro permite ajustar os limites de velocidade.

const byte LDR_PIN = A0;
const byte POT_PIN = A1;

const byte BOTAO_CONFIG = 12;
const byte BOTAO_OK = 13;

const byte LED_VERDE = 2;
const byte LED_AMARELO = 3;
const byte LED_VERMELHO = 4;

const byte BUZZER = 5;
const byte SERVO_PIN = 6;

// Funcoes responsaveis por apresentar mensagens no display.
// A funcao linhaLCD completa o espaco restante com brancos,
// evitando que caracteres de uma mensagem anterior permanecam na tela.

LiquidCrystal_I2C lcd(0x27, 16, 2);

// SERVO
// ATENCAO: este codigo utiliza um servomotor no pino D6.
// Se ele nao fizer parte da montagem fisica, remova a biblioteca,
// esta declaracao, o attach() e os comandos placa.write().
Servo placa;

// ==========================================
// Valores de funcionamento que podem ser ajustados conforme
// a montagem e a calibracao fisica do prototipo.

// ==========================================

// ALTERE PARA A DISTANCIA REAL ENTRE
// O CENTRO DOS DOIS SENSORES, EM METROS.
// Distancia usada no calculo da velocidade, em metros.
// ATENCAO: o valor atual e 0,05 m (5 cm). Meça a distancia
// real entre os pontos de deteccao dos sensores e atualize
// esta constante antes dos testes fisicos.
const float DISTANCIA_ENTRE_SENSORES = 0.05;

// Deteccao baseada na calibracao
const float DELTA_DETECCAO = 1.0;
// Antes era 0.5: o objeto so era
// "liberado" se a leitura voltasse a
// menos de 0,5 cm da base. O ruido do
// HC-SR04 e maior que isso, entao o
// sensor ficava preso como "ocupado".
const float DELTA_LIBERACAO = 1.0;

// Limites de velocidade
float limiteDia = 0.12;
float limiteNoite = 0.08;

const float VELOCIDADE_MIN = 0.01;
const float VELOCIDADE_MAX = 5.0;

// Leitura dos sensores
const unsigned long INTERVALO_LEITURA = 60;
const unsigned long TIMEOUT_ECO = 15000;

// Tempos
const unsigned long TEMPO_MAXIMO = 12000000UL;
const unsigned long TEMPO_RESULTADO = 3000;
const unsigned long DEBOUNCE = 35;
const unsigned long TEMPO_LUZ = 1000;
const unsigned long TEMPO_RECUPERACAO = 1500;

// Se a pista nao for liberada ate este
// tempo depois do resultado, libera
// mesmo assim (evita travar na tela).
const unsigned long TEMPO_LIBERACAO_MAX = 8000;

// Luminosidade
const int LIMIAR_NOITE = 350;
const int LIMIAR_DIA = 600;

// ==========================================
// Maquina de estados que organiza o funcionamento:
// INICIALIZANDO: preparacao e calibracao;
// AGUARDANDO: pronto para detectar uma passagem;
// MEDINDO: primeiro sensor ja detectou o objeto;
// RESULTADO: velocidade calculada e exibida;
// FALHA: alguma condicao impede a medicao confiavel.

// ==========================================

enum Estado {
  INICIALIZANDO,
  AGUARDANDO,
  MEDINDO,
  RESULTADO,
  FALHA
};

Estado estado = INICIALIZANDO;

enum Fase {
  PRIMEIRO_SENSOR,
  SEGUNDO_SENSOR
};

Fase fase = PRIMEIRO_SENSOR;

// ==========================================
// Variaveis que guardam os dados de funcionamento.
// Os vetores [0] e [1] representam, respectivamente, sensor 1 e sensor 2.

// ==========================================

// Calibracao
float distanciaBase[2] = {0, 0};
bool calibracaoValida[2] = {false, false};

// Presenca
bool presente[2] = {false, false};

byte contadorPresenca[2] = {0, 0};
byte contadorAusencia[2] = {0, 0};

// Leitura
byte sensorAtual = 0;
unsigned long ultimaLeitura = 0;

// Passagem
unsigned long inicioPassagem = 0;
unsigned long fimPassagem = 0;

// Resultado
unsigned long inicioResultado = 0;

// Recuperacao de falha
unsigned long inicioRecuperacao = 0;
unsigned long inicioFalha = 0;
Estado estadoAnterior = INICIALIZANDO;

// Luminosidade
bool modoNoturno = false;
unsigned long ultimaLeituraLuz = 0;
unsigned long inicioMudancaLuz = 0;
bool candidatoNoturno = false;

// Configuracao
// 0 = normal | 1 = ajustar dia | 2 = ajustar noite
byte menuConfig = 0;
int ultimoValorConfig = -1;

// Botoes
bool configAnterior = HIGH;
bool configEstavel = HIGH;
unsigned long configTempo = 0;

bool okAnterior = HIGH;
bool okEstavel = HIGH;
unsigned long okTempo = 0;

// Toque longo no OK funciona como CONFIG
// (util se o botao CONFIG falhar).
const unsigned long TEMPO_TOQUE_LONGO = 800;
unsigned long okInicioToque = 0;
bool okToqueLongoFeito = false;

// Mensagens
bool mostrandoMensagem = false;
unsigned long inicioMensagem = 0;

// Estatisticas
unsigned int totalVeiculos = 0;
unsigned int totalExcessos = 0;
unsigned int totalFalhas = 0;

// ==========================================
// LCD
// ==========================================

// Textos ficam na memoria FLASH (F()),
// economizando RAM.
// Escreve uma mensagem em uma das duas linhas do LCD.
// O texto e recebido em formato armazenado na memoria FLASH,
// economizando a memoria RAM limitada do Arduino Uno.
void linhaLCD(byte linha,
              const __FlashStringHelper* texto) {

  lcd.setCursor(0, linha);
  lcd.print(texto);

  int tamanho = strlen_P((PGM_P)texto);

  while (tamanho < 16) {
    lcd.print(' ');
    tamanho++;
  }
}

// Exibe a tela principal e informa se o sistema esta em modo diurno ou noturno.
void telaEspera() {

  if (modoNoturno) {
    linhaLCD(0, F("SPEEDGUARD"));
    linhaLCD(1, F("MODO NOTURNO"));
  }
  else {
    linhaLCD(0, F("SPEEDGUARD"));
    linhaLCD(1, F("MODO DIURNO"));
  }
}

// Mostra uma mensagem de falha na primeira linha e o motivo na segunda.
void telaFalha(const __FlashStringHelper* mensagem) {

  linhaLCD(0, F("FALHA SISTEMA"));
  linhaLCD(1, mensagem);
}

// Informa ao usuario que um objeto foi detectado e a medicao esta em andamento.
void telaMedicao() {

  linhaLCD(0, F("VEICULO DETECT."));
  linhaLCD(1, F("MEDINDO..."));
}

// Apresenta a velocidade calculada e a classificacao obtida.
void telaResultado(float velocidade,
                   const __FlashStringHelper* status) {

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(F("VEL:"));
  lcd.print(velocidade, 2);
  lcd.print(F(" m/s"));

  linhaLCD(1, status);
}

void mensagemTemporaria(const __FlashStringHelper* linha1,
                        const __FlashStringHelper* linha2) {

  linhaLCD(0, linha1);
  linhaLCD(1, linha2);

  mostrandoMensagem = true;
  inicioMensagem = millis();
}

// ==========================================
// Sinalizacao visual e sonora conforme o resultado da medicao.
// O servo tambem recebe uma posicao diferente em cada classificacao.

// ==========================================

// Desliga os tres LEDs antes de ativar apenas o LED correspondente ao estado.
void apagarLeds() {

  digitalWrite(LED_VERDE, LOW);
  digitalWrite(LED_AMARELO, LOW);
  digitalWrite(LED_VERMELHO, LOW);
}

// Resultado dentro da faixa normal: LED verde e buzzer desligado.
void sinalizarNormal() {

  apagarLeds();

  digitalWrite(LED_VERDE, HIGH);

  noTone(BUZZER);
  placa.write(0);
}

// Resultado proximo do limite: LED amarelo e buzzer desligado.
void sinalizarAtencao() {

  apagarLeds();

  digitalWrite(LED_AMARELO, HIGH);

  noTone(BUZZER);
  placa.write(45);
}

// Resultado acima do limite: LED vermelho, servo na posicao de alerta
// e sinal sonoro.
void sinalizarExcesso() {

  apagarLeds();

  digitalWrite(LED_VERMELHO, HIGH);

  placa.write(90);

  tone(BUZZER, 400000, 3000);
}

// Indica uma falha de leitura ou de funcionamento do sistema.
void sinalizarFalha() {

  apagarLeds();

  digitalWrite(LED_VERMELHO, HIGH);

  placa.write(0);

  tone(BUZZER, 600, 1800);
}

// ==========================================
// Na inicializacao, o sistema mede a distancia da pista vazia.
// Essa referencia permite identificar alteracoes causadas pela passagem
// de um objeto diante de cada sensor.

// ==========================================

// Dispara o sensor ultrassonico escolhido e calcula a distancia em centimetros.
// Retorna -1 quando nao ha eco ou quando a leitura esta fora da faixa aceita.
float medirDistancia(byte sensor) {

  byte trig = sensor == 0 ? TRIG1 : TRIG2;
  byte echo = sensor == 0 ? ECHO1 : ECHO2;

  digitalWrite(trig, LOW);
  delayMicroseconds(3);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duracao =
    pulseIn(echo, HIGH, TIMEOUT_ECO);

  if (duracao == 0) {
    return -1;
  }

  float distancia = duracao * 0.0343 / 2.0;

  if (distancia < 2 || distancia > 300) {
    return -1;
  }

  return distancia;
}

// Faz 20 tentativas de leitura para cada sensor.
// Se pelo menos 15 forem validas, calcula a media e salva como referencia.
// Se algum sensor nao puder ser calibrado, o sistema entra em falha.
void calibrarSensores() {

  lcd.clear();

  linhaLCD(0, F("CALIBRANDO..."));
  linhaLCD(1, F("PISTA LIVRE"));

  Serial.println(F("INICIANDO CALIBRACAO"));

  for (byte s = 0; s < 2; s++) {

    float soma = 0;
    byte leiturasValidas = 0;

    for (byte i = 0; i < 20; i++) {

      float distancia = medirDistancia(s);

      if (distancia >= 2) {
        soma += distancia;
        leiturasValidas++;
      }

      delay(60);
    }

    if (leiturasValidas >= 15) {

      distanciaBase[s] =
        soma / leiturasValidas;

      calibracaoValida[s] = true;

      Serial.print(F("BASE SENSOR "));
      Serial.print(s + 1);
      Serial.print(F(": "));
      Serial.print(distanciaBase[s]);
      Serial.println(F(" cm"));
    }
    else {

      calibracaoValida[s] = false;

      Serial.print(F("ERRO NA CALIBRACAO SENSOR "));
      Serial.println(s + 1);
    }
  }

  if (!calibracaoValida[0] ||
      !calibracaoValida[1]) {

    estado = FALHA;

    sinalizarFalha();

    telaFalha(F("ERRO SENSOR"));

    Serial.println(F("CALIBRACAO FALHOU"));

    return;
  }

  Serial.println(F("CALIBRACAO CONCLUIDA"));

  estado = AGUARDANDO;

  sinalizarNormal();

  telaEspera();
}

// ==========================================
// Compara a distancia atual com a distancia-base.
// A diferenca indica que existe algo diante do sensor.

// ==========================================

// Retorna verdadeiro quando a variacao da distancia ultrapassa o limite
// definido. O criterio depende de o sensor ja estar marcado como ocupado.
bool objetoDetectado(byte sensor, float distancia) {

  float diferenca =
    abs(distancia - distanciaBase[sensor]);

  if (!presente[sensor]) {
    return diferenca >= DELTA_DETECCAO;
  }

  return diferenca >= DELTA_LIBERACAO;
}

// Registra o instante em que o primeiro sensor detecta o objeto.
// A partir daqui, o sistema espera a deteccao pelo segundo sensor.
void iniciarPassagem() {

  inicioPassagem = micros();

  fase = SEGUNDO_SENSOR;
  estado = MEDINDO;

  Serial.println();
  Serial.println(F("SENSOR 1: INICIO DA PASSAGEM"));

  telaMedicao();
}

// ==========================================
// A velocidade media e calculada pela distancia entre sensores
// dividida pelo tempo decorrido entre as duas deteccoes.

// ==========================================

// Calcula o intervalo usando micros(), converte para segundos
// e aplica V = D / T. Depois valida e classifica a velocidade.
void calcularVelocidade(unsigned long fim) {

  unsigned long tempo =
    fim - inicioPassagem;

  if (tempo == 0) {

    estado = FALHA;
    totalFalhas++;

    sinalizarFalha();
    telaFalha(F("TEMPO INVALIDO"));

    return;
  }

  float segundos = tempo / 1000000.0;

  float velocidade =
    DISTANCIA_ENTRE_SENSORES / segundos;

  Serial.println();
  Serial.println(F("===== RESULTADO ====="));

  Serial.print(F("TEMPO: "));
  Serial.print(segundos, 4);
  Serial.println(F(" segundos"));

  Serial.print(F("VELOCIDADE: "));
  Serial.print(velocidade, 3);
  Serial.println(F(" m/s"));

  if (velocidade < VELOCIDADE_MIN ||
      velocidade > VELOCIDADE_MAX) {

    estado = FALHA;
    totalFalhas++;

    sinalizarFalha();
    telaFalha(F("VEL. INVALIDA"));

    Serial.println(F("VELOCIDADE INVALIDA"));

    return;
  }

  float limite =
    modoNoturno ? limiteNoite : limiteDia;

  totalVeiculos++;

  estado = RESULTADO;
  inicioResultado = millis();

  if (velocidade > limite) {

    totalExcessos++;

    sinalizarExcesso();

    telaResultado(
      velocidade,
      F("STATUS: EXCESSO")
    );

    Serial.println(F("CLASSIFICACAO: EXCESSO"));
  }

  else if (velocidade >= limite * 0.8) {

    sinalizarAtencao();

    telaResultado(
      velocidade,
      F("STATUS: ATENCAO")
    );

    Serial.println(F("CLASSIFICACAO: ATENCAO"));
  }

  else {

    sinalizarNormal();

    telaResultado(
      velocidade,
      F("STATUS: NORMAL")
    );

    Serial.println(F("CLASSIFICACAO: NORMAL"));
  }

  Serial.print(F("TOTAL VEICULOS: "));
  Serial.println(totalVeiculos);

  Serial.print(F("TOTAL EXCESSOS: "));
  Serial.println(totalExcessos);
}

// ==========================================
// Filtra leituras consecutivas para evitar deteccoes causadas por ruido.
// Sao exigidas duas confirmacoes para marcar presenca ou ausencia.

// ==========================================

// Atualiza os contadores de presenca/ausencia do sensor.
// Sensor 1 inicia a passagem; sensor 2 encerra a medicao.
void processarSensor(byte sensor, float distancia) {

  // Leitura sem eco e ignorada (igual ao
  // codigo do Tinkercad). Antes ela contava
  // como "objeto presente" e disparava
  // passagens falsas -> PASSAGEM TIMEOUT.
  if (distancia < 0) {
    return;
  }

  bool detectado =
    objetoDetectado(sensor, distancia);

  if (detectado) {

    contadorAusencia[sensor] = 0;

    if (contadorPresenca[sensor] < 3) {
      contadorPresenca[sensor]++;
    }

    if (contadorPresenca[sensor] >= 2 &&
        !presente[sensor]) {

      presente[sensor] = true;

      Serial.print(F("DETECCAO SENSOR "));
      Serial.println(sensor + 1);

      // Nao inicia medicao com o menu
      // de configuracao aberto.
      if (estado == AGUARDANDO &&
          menuConfig == 0 &&
          sensor == 0 &&
          fase == PRIMEIRO_SENSOR) {

        iniciarPassagem();
      }

      else if (estado == MEDINDO &&
               sensor == 1 &&
               fase == SEGUNDO_SENSOR) {

        Serial.println(F("SENSOR 2: FIM DA PASSAGEM"));

        fimPassagem = micros();

        calcularVelocidade(fimPassagem);
      }
    }
  }

  else {

    contadorPresenca[sensor] = 0;

    if (contadorAusencia[sensor] < 3) {
      contadorAusencia[sensor]++;
    }

    if (contadorAusencia[sensor] >= 2) {
      presente[sensor] = false;
    }
  }
}

// ==========================================
// Os sensores sao consultados alternadamente para reduzir interferencia
// entre os pulsos ultrassonicos. O intervalo e controlado por millis().

// ==========================================

// Realiza uma leitura por vez, processa o resultado e alterna o sensor atual.
void atualizarSonar() {

  unsigned long agora = millis();

  if (agora - ultimaLeitura < INTERVALO_LEITURA) {
    return;
  }

  ultimaLeitura = agora;

  float distancia =
    medirDistancia(sensorAtual);

  Serial.print(F("HC-SR04 "));
  Serial.print(sensorAtual + 1);
  Serial.print(F(": "));

  if (distancia < 0) {
    Serial.println(F("SEM ECO"));
  }
  else {
    Serial.print(distancia, 2);
    Serial.println(F(" cm"));
  }

  // Processa os sensores TAMBEM durante
  // a falha: e assim que o sistema percebe
  // a pista livre e volta ao normal.
  // (Medicao so comeca em AGUARDANDO.)
  if (calibracaoValida[sensorAtual]) {

    processarSensor(sensorAtual, distancia);
  }

  sensorAtual = 1 - sensorAtual;
}

// ==========================================
// Leitura do sensor de luminosidade.
// Ha uma faixa entre os limiares para evitar alternancia excessiva
// quando a iluminacao fica proxima do ponto de mudanca.

// ==========================================

// Atualiza o modo dia/noite. A mudanca so e confirmada se persistir
// pelo tempo definido em TEMPO_LUZ.
void atualizarLuz() {

  unsigned long agora = millis();

  if (agora - ultimaLeituraLuz < 100) {
    return;
  }

  ultimaLeituraLuz = agora;

  int luz = analogRead(LDR_PIN);

  bool desejado = modoNoturno;

  if (luz < LIMIAR_NOITE) {
    desejado = true;
  }

  else if (luz > LIMIAR_DIA) {
    desejado = false;
  }

  if (desejado != modoNoturno) {

    if (candidatoNoturno != desejado) {

      candidatoNoturno = desejado;
      inicioMudancaLuz = agora;
    }

    if (agora - inicioMudancaLuz >= TEMPO_LUZ) {

      modoNoturno = desejado;

      Serial.println(
        modoNoturno ?
        F("MODO NOTURNO") : F("MODO DIURNO")
      );

      if (estado == AGUARDANDO &&
          menuConfig == 0 &&
          !mostrandoMensagem) {

        telaEspera();
      }
    }
  }

  else {

    candidatoNoturno = modoNoturno;
    inicioMudancaLuz = agora;
  }
}

// ==========================================
// O potenciometro ajusta o limite diurno ou noturno conforme
// a opcao selecionada no menu de configuracao.

// ==========================================

// Converte a leitura analogica (0 a 1023) para a faixa permitida
// para o limite de velocidade escolhido.
int lerValorConfig() {

  int leitura = analogRead(POT_PIN);

  if (menuConfig == 1) {
    return map(leitura, 0, 1023, 5, 30);
  }

  return map(leitura, 0, 1023, 4, 20);
}

// Atualiza o LCD apenas quando o valor selecionado muda,
// evitando reescrever a tela continuamente.
void atualizarTelaConfig() {

  if (menuConfig == 0) {
    return;
  }

  int valor = lerValorConfig();

  // So redesenha quando o valor muda.
  // Antes o LCD era reescrito a cada
  // loop, deixando tudo lento e piscando.
  if (valor == ultimoValorConfig) {
    return;
  }

  ultimoValorConfig = valor;

  if (menuConfig == 1) {
    linhaLCD(0, F("AJUSTAR DIA"));
  }
  else {
    linhaLCD(0, F("AJUSTAR NOITE"));
  }

  linhaLCD(1, F(""));

  lcd.setCursor(0, 1);
  lcd.print(F("LIM: "));
  lcd.print(valor / 100.0, 2);
  lcd.print(F(" m/s"));
}

// Retorno sonoro dos botoes:
// bip agudo e curto = toque aceito
// bip grave e longo = toque bloqueado
void bipAceito() {
  tone(BUZZER, 2000, 60);
}

void bipBloqueado() {
  tone(BUZZER, 300, 400);
}

// Avanca pelo menu: ajuste diurno, ajuste noturno e saida.
// O acesso e bloqueado enquanto ha medicao, resultado, falha
// ou algum sensor indicando presenca.
void botaoConfigPressionado() {

  Serial.println(F("BOTAO CONFIG PRESSIONADO"));

  // Mostra no Serial POR QUE o botao
  // foi ignorado (ajuda no hardware real).
  if (estado != AGUARDANDO) {

    bipBloqueado();

    Serial.print(F("  IGNORADO: ESTADO ATUAL = "));

    if (estado == MEDINDO) {
      Serial.println(F("MEDINDO"));
    }
    else if (estado == RESULTADO) {
      Serial.println(F("RESULTADO"));
    }
    else if (estado == FALHA) {
      Serial.println(F("FALHA"));
    }
    else {
      Serial.println(F("INICIALIZANDO"));
    }

    return;
  }

  if (presente[0] || presente[1]) {

    bipBloqueado();

    Serial.print(F("  IGNORADO: SENSOR OCUPADO S1="));
    Serial.print(presente[0]);
    Serial.print(F(" S2="));
    Serial.println(presente[1]);

    return;
  }

  bipAceito();

  // Cancela mensagem temporaria para
  // ela nao sobrescrever o menu.
  mostrandoMensagem = false;

  if (menuConfig == 0) {
    menuConfig = 1;
  }
  else if (menuConfig == 1) {
    menuConfig = 2;
  }
  else {
    menuConfig = 0;
  }

  // Forca redesenhar a tela do menu.
  ultimoValorConfig = -1;

  if (menuConfig == 0) {

    Serial.println(F("CONFIGURACAO ENCERRADA"));
    telaEspera();
  }
  else {

    Serial.println(
      menuConfig == 1 ?
      F("AJUSTANDO LIMITE DIURNO") :
      F("AJUSTANDO LIMITE NOTURNO")
    );

    atualizarTelaConfig();
  }
}

// Salva o limite mostrado no menu. Fora do menu, reconhece o aviso
// e desliga o buzzer.
void botaoOkPressionado() {

  Serial.println(F("BOTAO OK PRESSIONADO"));

  if (menuConfig != 0) {

    bipAceito();

    int valor = lerValorConfig();

    if (menuConfig == 1) {

      limiteDia = valor / 100.0;

      Serial.print(F("LIMITE DIA: "));
      Serial.println(limiteDia);
    }

    else {

      limiteNoite = valor / 100.0;

      Serial.print(F("LIMITE NOITE: "));
      Serial.println(limiteNoite);
    }

    menuConfig = 0;
    ultimoValorConfig = -1;

    mensagemTemporaria(
      F("CONFIG. SALVA"),
      F("SISTEMA PRONTO")
    );

    return;
  }

  // Fora do menu: silencia o alarme
  // e confirma com um bip curto.
  noTone(BUZZER);
  bipAceito();

  Serial.println(F("AVISO RECONHECIDO"));
}

// ==========================================
// O debounce ignora pequenas oscilacoes eletricas dos contatos,
// evitando que um unico aperto seja interpretado varias vezes.

// ==========================================

// Verifica os botoes sem bloquear o programa.
// Um toque curto em OK executa a funcao de confirmacao;
// manter OK pressionado por 0,8 s aciona a funcao CONFIG.
void atualizarBotoes() {

  unsigned long agora = millis();

  bool leituraConfig =
    digitalRead(BOTAO_CONFIG);

  bool leituraOk =
    digitalRead(BOTAO_OK);

  if (leituraConfig != configAnterior) {

    configTempo = agora;
    configAnterior = leituraConfig;
  }

  if (agora - configTempo >= DEBOUNCE &&
      leituraConfig != configEstavel) {

    configEstavel = leituraConfig;

    if (configEstavel == LOW) {
      botaoConfigPressionado();
    }
  }

  if (leituraOk != okAnterior) {

    okTempo = agora;
    okAnterior = leituraOk;
  }

  if (agora - okTempo >= DEBOUNCE &&
      leituraOk != okEstavel) {

    okEstavel = leituraOk;

    if (okEstavel == LOW) {

      // Comecou a apertar: so marca o tempo.
      okInicioToque = agora;
      okToqueLongoFeito = false;
    }
    else if (!okToqueLongoFeito) {

      // Soltou antes do toque longo:
      // toque curto = funcao OK normal.
      botaoOkPressionado();
    }
  }

  // Segurando o OK por 0,8 s = CONFIG
  if (okEstavel == LOW &&
      !okToqueLongoFeito &&
      agora - okInicioToque >= TEMPO_TOQUE_LONGO) {

    okToqueLongoFeito = true;

    Serial.println(F("OK SEGURADO = CONFIG"));

    botaoConfigPressionado();
  }

  // Seguranca: se o sistema saiu da
  // espera, fecha o menu.
  if (menuConfig != 0 &&
      estado != AGUARDANDO) {

    menuConfig = 0;
    ultimoValorConfig = -1;
  }

  if (menuConfig != 0) {
    atualizarTelaConfig();
  }
}

// ==========================================
// Controla tempos limite, liberacao da pista e recuperacao automatica.
// A recuperacao so ocorre quando as condicoes de leitura permitem.

// ==========================================

// Usada quando um sensor fica preso como
// "ocupado": mede de novo a distancia
// base da pista e volta a aguardar.
// Limpa os indicadores de presenca e mede novamente a pista vazia.
// E uma tentativa de recuperar sensores que ficaram marcados como ocupados.
void recalibrarForcado() {

  Serial.print(F("LIBERACAO FORCADA S1="));
  Serial.print(presente[0]);
  Serial.print(F(" S2="));
  Serial.println(presente[1]);

  for (byte s = 0; s < 2; s++) {
    presente[s] = false;
    contadorPresenca[s] = 0;
    contadorAusencia[s] = 0;
  }

  fase = PRIMEIRO_SENSOR;
  inicioRecuperacao = 0;

  // Mostra CALIBRANDO por ~2,5 s e volta
  // para AGUARDANDO (ou FALHA se o sensor
  // realmente nao responder).
  calibrarSensores();

  if (estado == AGUARDANDO) {

    mensagemTemporaria(
      F("SENSORES RECALIB"),
      F("NOVA PASSAGEM")
    );
  }

  estadoAnterior = estado;
}

// Trata passagem incompleta, tempo de exibicao do resultado,
// liberacao da pista e recuperacao de falhas.
void atualizarControle() {

  unsigned long agora = millis();

  if (estado == MEDINDO) {

    if (micros() - inicioPassagem >
        TEMPO_MAXIMO) {

      estado = FALHA;
      totalFalhas++;

      sinalizarFalha();
      telaFalha(F("PASSAGEM TIMEOUT"));

      Serial.println(F("PASSAGEM INCOMPLETA"));
    }
  }

  if (estado == RESULTADO) {

    if (agora - inicioResultado >=
        TEMPO_RESULTADO) {

      bool pistaLivre =
        !presente[0] && !presente[1];

      bool tempoEsgotado =
        agora - inicioResultado >=
        TEMPO_LIBERACAO_MAX;

      if (pistaLivre || tempoEsgotado) {

        if (!pistaLivre) {

          // Sensor preso como "ocupado":
          // recalibra com a pista atual.
          recalibrarForcado();
          return;
        }

        estado = AGUARDANDO;

        fase = PRIMEIRO_SENSOR;

        sinalizarNormal();

        mensagemTemporaria(
          F("NOVA PASSAGEM"),
          F("SISTEMA PRONTO")
        );

        Serial.println(F("PRONTO PARA NOVA PASSAGEM"));
      }
    }
  }

  // Marca quando a falha comecou
  // (vale para qualquer tipo de falha).
  if (estado == FALHA &&
      estadoAnterior != FALHA) {

    inicioFalha = agora;
    inicioRecuperacao = 0;
  }

  estadoAnterior = estado;

  // Recuperacao automatica
  if (estado == FALHA) {

    // Erro de calibracao: so com RESET.
    if (!calibracaoValida[0] ||
        !calibracaoValida[1]) {
      return;
    }

    bool pistaLivre =
      !presente[0] &&
      !presente[1] &&
      contadorAusencia[0] >= 2 &&
      contadorAusencia[1] >= 2;

    bool liberar = false;

    if (pistaLivre) {

      // Pista precisa ficar livre por
      // 1,5 s seguidos antes de liberar.
      if (inicioRecuperacao == 0) {
        inicioRecuperacao = agora;
      }

      if (agora - inicioRecuperacao >=
          TEMPO_RECUPERACAO) {
        liberar = true;
      }
    }
    else {

      // Algo ainda na pista: zera a espera.
      inicioRecuperacao = 0;
    }

    // Sensor preso como "ocupado"
    // (ex.: PASSAGEM TIMEOUT): libera
    // mesmo assim depois do tempo maximo.
    if (!liberar &&
        agora - inicioFalha >=
        TEMPO_LIBERACAO_MAX) {

      // Recalibra com a pista atual. So
      // zerar os sensores fazia o mesmo
      // "objeto" ser detectado de novo e
      // gerar outro PASSAGEM TIMEOUT.
      recalibrarForcado();
      return;
    }

    if (liberar) {

      inicioRecuperacao = 0;

      estado = AGUARDANDO;
      estadoAnterior = AGUARDANDO;

      fase = PRIMEIRO_SENSOR;

      sinalizarNormal();

      mensagemTemporaria(
        F("FALHA RECUPERADA"),
        F("NOVA PASSAGEM")
      );

      Serial.println(F("FALHA RECUPERADA"));
      Serial.println(F("PRONTO PARA NOVA PASSAGEM"));
    }
  }
}

// ==========================================
// Controla mensagens que permanecem na tela por um tempo limitado
// e depois devolvem o LCD a tela principal.

// ==========================================

// Encerra a mensagem temporaria apos dois segundos.
void atualizarMensagem() {

  if (!mostrandoMensagem) {
    return;
  }

  if (millis() - inicioMensagem >= 2000) {

    mostrandoMensagem = false;

    if (estado == AGUARDANDO &&
        menuConfig == 0) {

      telaEspera();
    }
  }
}

// ==========================================
// setup() executa uma unica vez ao ligar ou reiniciar o Arduino.
// Configura pinos, bibliotecas, display, servo, botoes e calibracao inicial.

// ==========================================

// Inicializacao geral do hardware e do sistema.
void setup() {

  Serial.begin(9600);

  pinMode(TRIG1, OUTPUT);
  pinMode(TRIG2, OUTPUT);

  pinMode(ECHO1, INPUT);
  pinMode(ECHO2, INPUT);

  digitalWrite(TRIG1, LOW);
  digitalWrite(TRIG2, LOW);

  pinMode(BOTAO_CONFIG, INPUT_PULLUP);
  pinMode(BOTAO_OK, INPUT_PULLUP);

  // Le o estado real dos botoes no inicio
  // para nao gerar "toque fantasma".
  delay(5);

  configAnterior = digitalRead(BOTAO_CONFIG);
  configEstavel = configAnterior;

  okAnterior = digitalRead(BOTAO_OK);
  okEstavel = okAnterior;

  pinMode(LED_VERDE, OUTPUT);
  pinMode(LED_AMARELO, OUTPUT);
  pinMode(LED_VERMELHO, OUTPUT);

  pinMode(BUZZER, OUTPUT);

  placa.attach(SERVO_PIN);

  Wire.begin();

  lcd.init();
  lcd.backlight();

  apagarLeds();

  noTone(BUZZER);

  placa.write(0);

  modoNoturno =
    analogRead(LDR_PIN) < 475;

  candidatoNoturno = modoNoturno;

  lcd.clear();

  linhaLCD(0, F("SPEEDGUARD V4.1"));
  linhaLCD(1, F("INICIALIZANDO"));

  Serial.println(F("======================"));
  Serial.println(F("SPEEDGUARD V4.1"));
  Serial.println(F("======================"));

  // Diagnostico: solto deve ser HIGH.
  // Se aparecer LOW sem apertar, a ligacao
  // do botao (ou o pino) esta errada.
  Serial.print(F("BOTAO CONFIG (12) EM REPOUSO: "));
  Serial.println(configEstavel == HIGH ? F("HIGH (OK)") : F("LOW (ERRO!)"));

  Serial.print(F("BOTAO OK (13) EM REPOUSO: "));
  Serial.println(okEstavel == HIGH ? F("HIGH (OK)") : F("LOW (ERRO!)"));

  calibrarSensores();
}

// ==========================================
// loop() e repetido continuamente enquanto o Arduino estiver ligado.
// Cada funcao atualiza uma parte do sistema sem interromper as demais.

// ==========================================

// Ciclo principal: sensores, luminosidade, botoes, estados e mensagens.
void loop() {

  atualizarSonar();

  atualizarLuz();

  atualizarBotoes();

  atualizarControle();

  atualizarMensagem();
}