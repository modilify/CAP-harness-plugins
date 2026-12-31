#!/usr/bin/env node
// Copyright (c) 2026 Modilify
// SPDX-License-Identifier: AGPL-3.0-only

// Offline inventory only. Hardware commands always go through CAP's device broker.
import { hash } from 'node:crypto'
import { existsSync, readFileSync, statSync } from 'node:fs'

const read = (name) => readFileSync(new URL(name, import.meta.url))
const { name, version, cap } = JSON.parse(read('package.json'))
const locales = JSON.parse(read('locales.json'))
const args = process.argv.slice(2)
const index = args.findIndex(arg => arg === '--lang' || arg.startsWith('--lang='))
let requested
if (index >= 0) {
  const [flag, value] = args.splice(index, args[index] === '--lang' ? 2 : 1)
  requested = value ?? flag.slice('--lang='.length)
}
const { LC_ALL, LC_MESSAGES, LANG } = process.env
const locale = requested || process.env.CAP_LANGUAGE || LC_ALL || LC_MESSAGES || LANG || Intl.DateTimeFormat().resolvedOptions().locale
const messages = locales[locale.split(/[-_.@]/)[0].toLowerCase()] ?? locales.en
const t = key => messages['cli.' + key] ?? locales.en['cli.' + key]
if (args[0] === 'check') args.shift()
const help = args.length === 1 && ['--help', '-h'].includes(args[0])
if (requested === '' || requested?.startsWith('-') || (args.length && !help)) {
  console.error(t('usage'))
  process.exitCode = 2
} else if (help) {
  console.log(`cap plugin run ${name} check [--lang ${Object.keys(locales).join('|')}]  ${t('help')}`)
} else {
  function requireFile(path) {
    const entry = statSync(new URL(path, import.meta.url), { throwIfNoEntry: false })
    if (!entry?.isFile() || !entry.size) throw Error(t('missingFile') + ' · ' + path)
  }
  const native = process.platform === 'win32' ? '.pyd' : '.so'
  const files = existsSync(new URL('driver.py', import.meta.url))
    ? ['driver.py', 'arm.py', 'transport.py', 'protocol.py']
    : ['driver.pyc', ...['_driver', 'arm', 'transport', 'protocol'].map((name) => name + native)]
  for (const file of [...files, 'LICENSE', 'LICENSE.Unitree', 'README.md']) requireFile(file)
  const models = cap.models.map(({ model, methods = cap.methods }) => {
    requireFile(model + '.xml')
    const meshes = cap.release.assets.filter(path => path.startsWith(model + '/') && path.endsWith('.stl'))
    if (!meshes.length) throw Error(t('meshError') + ' · ' + model)
    for (const path of meshes) requireFile(path)
    requireFile('config/joint_calib_' + model + '.txt')
    return { hand: model, source: 'plugin:' + cap.id + '/' + model, methods: Object.keys(methods), meshes: meshes.length }
  })
  const vendor = {
    x86_64: 'a2cc36961fff64a6c93d41cb9393534e2e14b1a31ed546d011f2630d87ccf976',
    aarch64: 'cb5e8eeef5dac50991e9181c25abd46bbb77d893f475cc2f629a3401ec19a2a1',
  }
  for (const [arch, expected] of Object.entries(vendor)) {
    const prefix = 'native/' + arch + '/'
    requireFile(prefix + 'libmotor_controller.so.0')
    if (hash('sha256', read(prefix + 'libmotor_controller.so.0')) !== expected)
      throw Error(t('sdkError') + ' · ' + arch)
    requireFile(prefix + 'libr1_7a.so')
  }
  console.log(JSON.stringify({
    name, version, models, sdk: '0.1.0',
    filesChecked: true, hardwareTested: false,
  }))
}
