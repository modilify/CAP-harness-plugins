#!/usr/bin/env node
// Copyright (c) 2026 Modilify
// SPDX-License-Identifier: AGPL-3.0-only

// A standalone package can be checked before Python is installed.
import { lstatSync, readFileSync } from 'node:fs'
import { parseArgs } from 'node:util'

const file = path => new URL(path, import.meta.url)
const read = path => readFileSync(file(path), 'utf8')
const { name, version, cap } = JSON.parse(read('package.json'))
const locales = JSON.parse(read('locales.json'))
const { CAP_LANGUAGE, LC_ALL, LC_MESSAGES, LANG } = process.env
let language = CAP_LANGUAGE || LC_ALL || LC_MESSAGES || LANG || Intl.DateTimeFormat().resolvedOptions().locale
const t = key => (locales[language.split(/[-_.@]/)[0].toLowerCase()] ?? locales.en)['cli.' + key]

function present(path) {
  const stat = lstatSync(file(path), { throwIfNoEntry: false })
  return stat?.isFile() && stat.size > 0
}

function checkModel({ model, config }) {
  if (!/^[a-z][a-z0-9_]*$/.test(model) || config.profile.default !== model)
    throw Error(t('manifestError'))
  if (!present(model + '.xml')) throw Error(t('missingFile') + ' · ' + model + '.xml')
  const xml = read(model + '.xml')
  const meshes = [...xml.matchAll(/<mesh\s[^>]*\bfile=["']([^"']+)["']/g)].map(match => match[1])
  if (!meshes.length) throw Error(t('manifestError'))
  for (const mesh of meshes) {
    const path = model + '/' + mesh
    if (!/^[\w-]+\.stl$/.test(mesh) || !present(path)) throw Error(t('missingFile') + ' · ' + path)
    const bytes = readFileSync(file(path))
    if (bytes.length <= 84 || bytes.length !== 84 + 50 * bytes.readUInt32LE(80))
      throw Error(t('manifestError') + ' · ' + path)
  }
  return { source: 'plugin:' + cap.id + '/' + model, meshes: meshes.length }
}

function check() {
  const ext = process.platform === 'win32' ? '.pyd' : '.so'
  const files = present('driver.py') ? ['driver.py', 'telemetry.py', 'calibration.py']
    : ['driver.pyc', '_driver' + ext, 'telemetry' + ext, 'calibration' + ext]
  for (const path of [...files, 'LICENSE', 'SOURCE_LICENSE.txt', 'README.md'])
    if (!present(path)) throw Error(t('missingFile') + ' · ' + path)
  if (cap.id !== 'b601_dm' || cap.models?.length !== 1 || cap.models[0].model !== 'arm' ||
      !cap.methods?.plan || !cap.methods?.observe)
    throw Error(t('manifestError'))
  console.log(JSON.stringify({
    name, version, models: cap.models.map(checkModel), methods: Object.keys(cap.methods), filesChecked: true,
  }))
}

function main() {
  let args
  try {
    args = parseArgs({ allowPositionals: true, options: { lang: { type: 'string' }, help: { type: 'boolean', short: 'h' } } })
  } catch {
    // Report malformed flags in the environment's language.
  }
  if (args?.values.lang) language = args.values.lang
  if (!args || args.values.lang === '' || (args.positionals.length && args.positionals.join(' ') !== 'check')) {
    console.error(t('usage'))
    process.exitCode = 2
  } else if (args.values.help) {
    console.log('cap plugin run ' + name + ' check [--lang ' + Object.keys(locales).join('|') + ']  ' + t('help'))
  } else {
    check()
  }
}

main()
