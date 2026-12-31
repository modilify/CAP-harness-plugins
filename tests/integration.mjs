// Copyright (c) 2026 Modilify
// SPDX-License-Identifier: AGPL-3.0-only

import { execFileSync } from 'node:child_process'
import { globSync } from 'node:fs'
import { delimiter, join, resolve, sep } from 'node:path'

// Resolve plugin imports from the checkout, and CAP from its published Python environment.
const repo = resolve(import.meta.dirname, '..')
const cap = resolve(process.argv[2])
const platform = process.platform + '-' + process.arch
const extension = { win32: 'dll', darwin: 'dylib', linux: 'so' }[process.platform]
const modules = globSync('*/tests/integration/test_*.py', { cwd: repo })
  .map(file => file.slice(0, -3).split(sep).join('.')).sort()
if (!modules.length) throw Error('No plugin integration tests found')

execFileSync('pixi', [
  'run', '--manifest-path', join(cap, 'pixi.toml'), '--locked', '-e', 'default',
  'python', '-B', '-m', 'unittest', ...modules,
], {
  stdio: 'inherit',
  env: {
    ...process.env,
    PYTHONPATH: [repo, cap].join(delimiter),
    CAP_TF_LIBRARY: join(cap, 'native', platform, 'cap_tf.' + extension),
  },
})
