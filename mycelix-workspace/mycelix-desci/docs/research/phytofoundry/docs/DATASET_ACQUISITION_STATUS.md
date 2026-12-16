# Five-fruit phenolics dataset — acquisition status

## Dataset identity

- Title: Targeted and untargeted determination of phenolic compounds in underutilised fruit matrices in South Africa
- DOI: 10.17632/f67xvywyjz.1; version 1; published 28 August 2026
- Licence: CC BY 4.0
- Mendeley record: https://data.mendeley.com/datasets/f67xvywyjz/1
- GALA record: https://gala.gre.ac.uk/id/eprint/54406/

The GALA accession preview lists:

| Code | Species | Common name | Selection/location |
|---|---|---|---|
| ARC1 | Dovyalis caffra | Kei apple | Mananga / Nelspruit |
| ARC2 | Carissa edulis | Simple-spined num-num | Nelspruit |
| ARC3 | Dovyalis longispina | Natal apricot | Nelspruit |
| ARC4 | Vangueria infausta | Wild medlar | Nelspruit |
| BH8 | Sclerocarya birrea | Marula | Druey / Burgershall |

## What was actually retrieved

1. Mendeley landing-page metadata and licence.
2. GALA one-page accession metadata PDF.
3. GALA two-page dataset-description PDF, naming the 282 KB XLSX file: Raw Data_SA Underutilised Fruit Phenolics.xlsx.

**The XLSX itself has not been retrieved or inspected.** The GALA links point to PDFs, not the spreadsheet binary. Mendeley API documentation describes OAuth2 authorization for dataset/file API operations; the Download All control does not expose a direct file UUID or download URI in accessible page text. Direct network retrieval from this execution environment also failed at DNS resolution. No file ID or URL is guessed.

Tracking issue: https://github.com/Luminous-Dynamics/mycelix/issues/6963

## Acquisition checklist

- Obtain exact version 1 XLSX from Mendeley Data or the dataset authors.
- Preserve bytes, filename, version, URL, retrieval timestamp, licence and SHA-256.
- Run the non-destructive workbook auditor; inventory sheets, hidden sheets, dimensions, formulas and candidate headers.
- Manually determine biological samples, pooled samples, extraction replicates, injections, pooled QC, blanks and standards.
- Resolve ARC material to genebank lot/source-tree/sample lineage where records allow.
- Separate targeted standard-confirmed quantities from putatively annotated untargeted features.
- Only then create a harmonized derivative with raw-to-derived lineage and attribution.
