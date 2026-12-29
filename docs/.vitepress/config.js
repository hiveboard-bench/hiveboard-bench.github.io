import { defineConfig } from 'vitepress'

export default defineConfig({
  title: 'HiveBoard Documentation',
  description: 'Documentation for the HiveBoard 3D-printed robotic and prosthetic manipulation benchmark.',
  lang: 'en-US',
  base: '/hivedocs/',
  outDir: '../dist/hivedocs',
  cleanUrls: true,
  lastUpdated: true,
  appearance: false,
  sitemap: {
    hostname: 'https://hiveboard-bench.github.io/hivedocs/'
  },
  transformPageData(pageData) {
    if (pageData.isNotFound) return

    const canonicalUrl = `https://hiveboard-bench.github.io/hivedocs/${pageData.relativePath}`
      .replace(/index\.md$/, '')
      .replace(/\.md$/, '')

    const pageTitle = pageData.title && pageData.title !== 'HiveBoard Documentation'
      ? `${pageData.title} | HiveBoard Documentation`
      : 'HiveBoard Documentation'
    const pageDesc =
      pageData.description ||
      'Documentation for the HiveBoard 3D-printed robotic and prosthetic manipulation benchmark.'

    pageData.frontmatter.head ??= []
    pageData.frontmatter.head.push(
      ['link', { rel: 'canonical', href: canonicalUrl }],
      ['meta', { property: 'og:type', content: 'article' }],
      ['meta', { property: 'og:site_name', content: 'HiveBoard' }],
      ['meta', { property: 'og:title', content: pageTitle }],
      ['meta', { property: 'og:description', content: pageDesc }],
      ['meta', { property: 'og:url', content: canonicalUrl }],
      ['meta', { property: 'og:image', content: 'https://hiveboard-bench.github.io/assets/og-image.png' }],
      ['meta', { name: 'twitter:card', content: 'summary_large_image' }],
      ['meta', { name: 'twitter:title', content: pageTitle }],
      ['meta', { name: 'twitter:description', content: pageDesc }],
      ['meta', { name: 'twitter:image', content: 'https://hiveboard-bench.github.io/assets/og-image.png' }]
    )
  },
  head: [
    ['meta', { name: 'theme-color', content: '#23527c' }],
    ['link', { rel: 'icon', href: '/hivedocs/images/hiveboard-mark.svg' }]
  ],
  themeConfig: {
    logo: '/images/hiveboard-mark.svg',
    siteTitle: 'HiveBoard',
    search: { provider: 'local' },
    nav: [
      { text: 'Contribute', link: '/contribute/' },
      { text: 'Project website', link: 'https://hiveboard-bench.github.io/' },
      { text: 'GitHub', link: 'https://github.com/hiveboard-bench/HiveBoard' }
    ],
    sidebar: [
      {
        text: 'Getting Started',
        items: [
          { text: 'Introduction', link: '/' },
          { text: 'Benchmark Overview', link: '/getting-started/overview' },
          { text: 'Getting Started', link: '/getting-started/quick-start' }
        ]
      },
      {
        text: 'Hardware',
        items: [
          { text: '3D Printing', link: '/hardware/printing' },
          { text: 'Assembly and Mounting', link: '/hardware/assembly' },
          { text: 'Attachment Reference', link: '/hardware/modules' },
          { text: 'ArUco Cell', link: '/hardware/aruco-cell' },
          { text: 'Ball Valve — 360° Variant', link: '/hardware/ball-valve-360' }
        ]
      },
      {
        text: 'Benchmark',
        items: [
          { text: 'How to Perform Each Task', link: '/benchmark/tasks' },
          { text: 'Evaluation Runner', link: '/benchmark/evaluation-runner' },
          { text: 'Evaluation Protocol', link: '/benchmark/protocol' },
          { text: 'Trial Logging', link: '/benchmark/logging' },
          { text: 'Reporting Results', link: '/benchmark/results' }
        ]
      },
      {
        text: 'Data Collection',
        items: [
          { text: 'DataHive', link: '/guides/datahive' }
        ]
      },
      {
        text: 'Simulation',
        items: [
          { text: 'Simulation Assets', link: '/simulation/assets' },
          { text: 'Isaac Lab Integration', link: '/simulation/isaac-lab' },
          { text: 'Simulation Workflows', link: '/simulation/workflows' }
        ]
      },
      {
        text: 'Contributions',
        items: [
          { text: 'Open Calls', link: '/contribute/' },
          { text: 'Learning Datasets', link: '/contribute/evaluations' },
          { text: 'Activities of Daily Living', link: '/contribute/adl' },
          { text: 'Bimanual Manipulation', link: '/contribute/bimanual' },
          { text: 'Requirements and Credit', link: '/contribute/requirements' },
          { text: 'Adding an Attachment', link: '/guides/new-attachment' }
        ]
      },
      {
        text: 'Reference',
        items: [
          { text: 'Terminology', link: '/reference/terminology' },
          { text: 'Repository Structure', link: '/reference/repositories' },
          { text: 'Troubleshooting', link: '/reference/troubleshooting' },
          { text: 'Citation', link: '/reference/citation' }
        ]
      }
    ],
    socialLinks: [
      { icon: 'github', link: 'https://github.com/hiveboard-bench/HiveBoard' }
    ],
    footer: {
      message: 'HiveBoard documentation',
      copyright: 'Copyright © 2026 HiveBoard contributors'
    },
    outline: { level: [2, 3], label: 'On this page' },
    docFooter: { prev: 'Previous', next: 'Next' },
    lastUpdated: { text: 'Updated' }
  }
})
