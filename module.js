console.log('=== MODULE CHARGÉ ===')

var fs = process.mainModule.require('fs')

var sessionPath = null
for (var i = 0; i < process.argv.length; i++) {
  if (process.argv[i] === '--load') {
    sessionPath = process.argv[i + 1]
    break
  }
}
console.log('session path:', sessionPath)

var manettes = {}
var marches = {}
var marchesTarget = {}
var marchesParams = {}  // 'ip:port' → [a, b] lus dans le script du bouton (/marche vitesse a b)
var MARCHES = [101, 102, 103, 104, 105, 106, 107, 108, 109, 118, 119]

// Mode renvoi : /bouton2 = 1 → la manette pilote uniquement 192.168.2.120:9997
//               /bouton3 = 1 → retour au mode normal
var RENVOI_CIBLE = '192.168.2.120:9997'
var modeRenvoi = false

// Flaques, fleurs et bibrics : si NNN_manette_g est actif, chaque axe listé fait bouger son fader.
// Le fader envoie lui-même la valeur à son robot (adresse /servo1 ou /servo2 et port définis dans la session)
var MANETTES_G = {
  // flaques
  110: { '/axe1': 'servo1_110' },
  111: { '/axe1': 'servo1_111' },
  112: { '/axe1': 'servo1_112' },
  113: { '/axe1': 'servo1_113' },
  // fleurs
  114: { '/axe1': 'rotation_fleur_114', '/axe3': 'feuille_fleur_114' },
  115: { '/axe1': 'rotation_fleur_115', '/axe3': 'feuille_fleur_115' },
  // bibrics
  116: { '/axe1': 'servo1_116', '/axe3': 'servo2_116' },
  117: { '/axe1': 'servo1_117', '/axe3': 'servo2_117' }
}
var ROBOTS_G = Object.keys(MANETTES_G).map(Number)
var manettesG = {}

// État des boutons enable_dyna_118 / enable_dyna_119 (lu sur les messages /dynamixel envoyés)
var dynas = {}

// État des boutons active_xxx des flaques (lu sur les messages /relais envoyés)
var relais = {}
var RELAIS = [113]

// Boutons manette → mode du menu mode_xxx (/mode 0, 1 ou 2)
var BOUTONS_MODE = { '/bouton14': 0, '/bouton12': 1, '/bouton15': 2 }

module.exports = {

  oscInFilter: function(data) {

    // Changement de mode (bouton2 / bouton3)
    if (data.address === '/bouton2' && data.args.length && data.args[0].value == 1) {
      modeRenvoi = true
      console.log('MODE RENVOI → ' + RENVOI_CIBLE)
      receive('/cervestin', 1)  // allume le bouton cervestin
      return data
    }
    if (data.address === '/bouton3' && data.args.length && data.args[0].value == 1) {
      modeRenvoi = false
      console.log('MODE NORMAL')
      receive('/cervestin', 0)  // éteint le bouton cervestin
      return data
    }

    // Mode renvoi : messages manette (/axeN, /boutonN) renvoyés tels quels vers 192.168.2.120:9997
    // et bloqués pour tout le reste (robots, widgets et leurs scripts)
    if (modeRenvoi && /^\/(axe|bouton)\d+$/.test(data.address)
        && data.address !== '/bouton2' && data.address !== '/bouton3') {
      try {
        var args = [RENVOI_CIBLE, data.address]
        for (var i = 0; i < data.args.length; i++) args.push(data.args[i])
        send.apply(null, args)
      } catch(e) {
        console.log('send erreur renvoi:', e.message)
      }
      return
    }

    // Bouton5 → désélectionne tous les boutons manette (xxx_manette, xxx_manette_g, all_manette)
    // /SET agit comme un clic : chaque bouton s'éteint et envoie son état
    if (data.address === '/bouton5' && data.args[0].value == 1) {
      var ids = ['all_manette', '121_manette']
      for (var i = 0; i < MARCHES.length; i++) ids.push(MARCHES[i] + '_manette')
      for (var i = 0; i < ROBOTS_G.length; i++) ids.push(ROBOTS_G[i] + '_manette_g')
      for (var i = 0; i < ids.length; i++) receive('/SET', ids[i], 0)
      for (var num in manettes) manettes[num] = false
      for (var num in manettesG) manettesG[num] = false
      console.log('bouton5 → toutes les manettes désélectionnées')
      return data
    }

    // Bouton1 → home_118 / home_119 (si leur bouton manette est actif)
    // Boutons en mode push : /SET suit l'appui (1) et le relâchement (0) et envoie /home à leur cible
    if (data.address === '/bouton1') {
      var appui = data.args[0].value == 1 ? 1 : 0
      var robotsHome = [118, 119]
      for (var i = 0; i < robotsHome.length; i++) {
        var num = robotsHome[i]
        if (manettes[num]) {
          console.log('bouton1 → home_' + num, appui)
          receive('/SET', 'home_' + num, appui)
        }
      }
      return data
    }

    // Bouton11 → bascule enable_dyna_118 / enable_dyna_119 (si leur bouton manette est actif)
    //          → bascule active_113 (si 113_manette_g est actif)
    // /SET agit comme un clic : le bouton change d'état et envoie /dynamixel 1 ou 0 à sa cible
    if (data.address === '/bouton11' && data.args[0].value == 1) {
      var robotsDyna = [118, 119]
      for (var i = 0; i < robotsDyna.length; i++) {
        var num = robotsDyna[i]
        if (manettes[num]) {
          var etat = dynas[num] ? 0 : 1
          dynas[num] = etat === 1
          console.log('bouton11 → enable_dyna_' + num, etat)
          receive('/SET', 'enable_dyna_' + num, etat)
        }
      }
      for (var i = 0; i < RELAIS.length; i++) {
        var num = RELAIS[i]
        if (manettesG[num]) {
          var etat = relais[num] ? 0 : 1
          relais[num] = etat === 1
          console.log('bouton11 → active_' + num, etat)
          receive('/SET', 'active_' + num, etat)
        }
      }
      return data
    }

    // Bouton13 → bascule chaque marche_xxx (si le bouton manette correspondant est actif)
    // /SET agit comme un clic : le bouton change d'état et son script envoie /marche ou /servo1 90
    if (data.address === '/bouton13' && data.args[0].value == 1) {
      for (var i = 0; i < MARCHES.length; i++) {
        var num = MARCHES[i]
        if (manettes[num]) {
          var etat = marches[num] ? 0 : 1
          marches[num] = etat === 1
          console.log('bouton13 → marche_' + num, etat)
          receive('/SET', 'marche_' + num, etat)
        }
      }
      return data
    }

    // Bouton14 / 12 / 15 → menu mode_xxx sur 0 / 1 / 2
    // (boulettes si xxx_manette actif, flaques, fleurs et bibrics si xxx_manette_g actif)
    // /SET agit comme un choix dans le menu : il change et envoie /mode à son robot
    if (data.address in BOUTONS_MODE && data.args[0].value == 1) {
      var mode = BOUTONS_MODE[data.address]
      var robotsMode = []
      for (var i = 0; i < MARCHES.length; i++) if (manettes[MARCHES[i]]) robotsMode.push(MARCHES[i])
      for (var i = 0; i < ROBOTS_G.length; i++) if (manettesG[ROBOTS_G[i]]) robotsMode.push(ROBOTS_G[i])
      for (var i = 0; i < robotsMode.length; i++) {
        console.log(data.address + ' → mode_' + robotsMode[i], mode)
        receive('/SET', 'mode_' + robotsMode[i], mode)
      }
      return data
    }

    // Bouton10 → /reverse 1 ou 0 pour les robots 118 et 119 (si leur bouton manette est actif)
    if (data.address === '/bouton10') {
      var reverse = data.args[0].value == 1 ? 1 : 0
      var robotsReverse = [118, 119]
      for (var i = 0; i < robotsReverse.length; i++) {
        var num = robotsReverse[i]
        if (!manettes[num]) continue
        var cible = marchesTarget[num] || ('192.168.2.' + num + ':8888')
        console.log('reverse robot', num, '→', cible, reverse)
        try {
          send(cible, '/reverse', reverse)
        } catch(e) {
          console.log('send erreur bouton10:', e.message)
        }
      }
      return data
    }

    // Flaques et fleurs : axes (-1..1) → faders (400..2600), selon MANETTES_G
    // /SET agit comme si on bougeait le fader : il se déplace et envoie la valeur à son robot
    if (data.address === '/axe1' || data.address === '/axe3') {
      var v = Math.max(-1, Math.min(1, data.args[0].value))
      var pulse = Math.round(400 + (v + 1) / 2 * (2600 - 400))
      for (var i = 0; i < ROBOTS_G.length; i++) {
        var num = ROBOTS_G[i]
        var fader = MANETTES_G[num][data.address]
        if (manettesG[num] && fader) {
          try {
            receive('/SET', fader, pulse)
          } catch(e) {
            console.log('send erreur manette_g ' + num + ':', e.message)
          }
        }
      }
    }

    // Axe1 → servo1
    if (data.address === '/axe1') {
      var value = data.args[0].value
      var mapped = Math.round(0 + (value + 1) / 2 * (180 - 0))

      var robots = [101, 102, 103, 104, 105, 106, 107, 108, 109, 118, 119]
      for (var i = 0; i < robots.length; i++) {
        var num = robots[i]
        if (manettes[num]) {
          try {
            send('192.168.2.' + num + ':8888', '/servo1', mapped)
          } catch(e) {
            console.log('send erreur axe1:', e.message)
          }
          receive('127.0.0.1:8082', '/servo1_' + num, mapped)
        }
      }
      return data
    }

    // Axe6 → marche (boutons marche_xxx listés dans MARCHES)
    if (data.address === '/axe6') {
      var value = Math.max(0, Math.min(1, data.args[0].value))
      var vitesse = Math.round(500 + value * (20 - 500))

      for (var i = 0; i < MARCHES.length; i++) {
        var num = MARCHES[i]
        if (marches[num]) {
          // Adresse OSC du bouton (target mémorisé), sinon adresse par défaut
          var cible = marchesTarget[num] || ('192.168.2.' + num + ':8888')
          // Paramètres du script du bouton, sinon 70 110 par défaut
          var params = marchesParams[cible] || [70, 110]
          try {
            if (value === 0) {
              // Axe6 à 0 → arrêt
              console.log('marche robot', num, '→', cible, 'servo1 90')
              send(cible, '/servo1', 90)
            } else {
              console.log('marche robot', num, '→', cible, 'vitesse', vitesse, params[0], params[1])
              send(cible, '/marche', vitesse, params[0], params[1])
            }
          } catch(e) {
            console.log('send erreur axe6:', e.message)
          }
        }
      }
      return data
    }

    return data
  },

  oscOutFilter: function(data) {

    // Clic sur le bouton cervestin → active / désactive le mode renvoi (message bloqué, rien n'est envoyé)
    if (data.address === '/cervestin') {
      modeRenvoi = data.args.length > 0 && data.args[0].value == 1
      console.log(modeRenvoi ? 'MODE RENVOI → ' + RENVOI_CIBLE + ' (bouton cervestin)' : 'MODE NORMAL (bouton cervestin)')
      return
    }

    var robots = [101, 102, 103, 104, 105, 106, 107, 108, 109, 118, 119]
    for (var i = 0; i < robots.length; i++) {
      var num = robots[i]

      // Mémoriser l'état des manettes
      if (data.address === '/' + num + '_manette') {
        manettes[num] = data.args[0].value === 1
        console.log('manette_' + num + ':', manettes[num])
      }
    }

    // Mémoriser l'état des boutons NNN_manette_g des flaques et fleurs (adresse /NNN/manette/g)
    for (var i = 0; i < ROBOTS_G.length; i++) {
      var num = ROBOTS_G[i]
      if (data.address === '/' + num + '/manette/g') {
        manettesG[num] = data.args[0].value === 1
        console.log(num + '_manette_g:', manettesG[num])
      }
    }

    // Mémoriser l'état et l'adresse OSC des boutons marche_xxx listés dans MARCHES
    var m = /^\/marche_(\d+)$/.exec(data.address)
    if (m) {
      var n = parseInt(m[1])
      if (MARCHES.indexOf(n) !== -1) {
        marches[n] = data.args[0].value === 1
        if (data.host && data.port) marchesTarget[n] = data.host + ':' + data.port
        console.log('marche_' + n + ':', marches[n], marchesTarget[n] || '')
      }
    }

    // Mémoriser l'état des enable_dyna_xxx (message /dynamixel vers 192.168.2.xxx)
    if (data.address === '/dynamixel' && data.host && data.args.length) {
      var d = /^192\.168\.2\.(\d+)$/.exec(data.host)
      if (d) {
        dynas[parseInt(d[1])] = data.args[0].value == 1
        console.log('enable_dyna_' + d[1] + ':', dynas[parseInt(d[1])])
      }
    }

    // Mémoriser l'état des active_xxx (message /relais vers 192.168.2.xxx)
    if (data.address === '/relais' && data.host && data.args.length) {
      var r = /^192\.168\.2\.(\d+)$/.exec(data.host)
      if (r) {
        relais[parseInt(r[1])] = data.args[0].value == 1
        console.log('active_' + r[1] + ':', relais[parseInt(r[1])])
      }
    }

    // Mémoriser les 2 derniers arguments de /marche envoyés par le script d'un bouton
    if (data.address === '/marche' && data.host && data.port && data.args.length >= 3) {
      marchesParams[data.host + ':' + data.port] = [data.args[1].value, data.args[2].value]
    }

    // Exporter les noms de séquences
    if (data.address === '/exporter_noms') {
      var json = data.args[0].value
      var noms = JSON.parse(json)
      var newValues = {}
      for (var num in noms) {
        newValues[noms[num]] = parseInt(num)
      }
      try {
        var session = JSON.parse(fs.readFileSync(sessionPath, 'utf8'))
        var widgets = session.content.widgets
        for (var i = 0; i < widgets.length; i++) {
          if (widgets[i].id === 'stockage_noms') {
            widgets[i].values = newValues
            console.log('stockage_noms mis à jour !')
            break
          }
        }
        fs.writeFileSync(sessionPath, JSON.stringify(session, null, 2), 'utf8')
        console.log('Session sauvegardée avec', Object.keys(newValues).length, 'noms !')
      } catch(e) {
        console.log('Erreur:', e.message)
      }
      return
    }

    return data
  }
}